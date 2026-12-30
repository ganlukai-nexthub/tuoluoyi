using System;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO.Ports;
using System.Threading;
using System.Windows.Forms;

namespace MotorUpperComputer
{
    /// <summary>
    /// New, independent WinForms motor upper computer. The original
    /// GyroUpperComputer project is neither referenced nor modified.
    /// </summary>
    public sealed class MainForm : Form
    {
        private static readonly Color BackgroundColor = Color.FromArgb(12, 18, 28);
        private static readonly Color CardColor = Color.FromArgb(22, 32, 47);
        private static readonly Color InputColor = Color.FromArgb(15, 24, 36);
        private static readonly Color CardBorderColor = Color.FromArgb(39, 55, 76);
        private static readonly Color TextColor = Color.FromArgb(238, 244, 250);
        private static readonly Color MutedColor = Color.FromArgb(142, 160, 180);
        private static readonly Color AccentColor = Color.FromArgb(55, 211, 184);
        private static readonly Color WarningColor = Color.FromArgb(255, 184, 77);
        private static readonly Color ErrorColor = Color.FromArgb(255, 104, 112);
        private const double NominalCountsPerDegree = CanProtocol.Rotate360TargetRaw / 360.0;
        private const uint PidSpeedRaw = 500;
        private const uint PidAccelerationRaw = 500;
        private const int PidUpdateMilliseconds = 1000;
        private const double PidForwardToleranceDegrees = 0.45;
        private const double PidReturnToleranceDegrees = 0.50;
        private const int PidStableUpdatesRequired = 3;
        private const double PidPhaseTimeoutSeconds = 180.0;
        private const double GyroFeedbackFilterAlpha = 0.04;
        // Display-only stationary stabilization. Holding torque can make the
        // shaft-mounted gyro show small creep and alternating rate spikes even
        // though the commanded encoder position is unchanged. Enter the hold
        // from the measured angle range (not an instantaneous rate sample),
        // and leave it only for sustained same-direction real rotation.
        private const int GyroHoldReleaseRateRaw = 700;
        private const double GyroHoldReleaseAngleDegrees = 0.20;
        private const double GyroHoldQuietSeconds = 1.20;
        private const double GyroHoldQuietRangeDegrees = 0.45;
        private const int GyroHoldReleaseSamplesRequired = 5;
        private const int GyroPreLockAverageSamples = 32;
        private const uint DirectSpeedRaw = 500;
        private const uint DirectAccelerationRaw = 500;
        // Protocol speed raw is 0.1 mm/s of output circumference. The
        // calibrated positive travel is about 2380 counts/revolution and each
        // raw position count is 0.1 mm, so one output revolution is about
        // 238.0 mm. RPM = raw * 0.1 * 60 / 238.0.
        private const double OutputCircumferenceMm = 238.0;
        private static readonly double[] CalibratedAngles =
            new double[] { 0.0, 90.0, 180.0, 360.0, 720.0 };
        private static readonly double[] CountsAt5Rpm =
            new double[] { 0.0, 625.0, 1252.0, 2449.0, 4844.0 };
        private static readonly double[] CountsAt15Rpm =
            new double[] { 0.0, 606.0, 1154.0, 2393.0, 4869.0 };
        private const double GyroTrackingAllowedErrorDegrees = 0.50;
        private const double GyroTrackingTargetErrorDegrees = 0.40;
        // Positive 90-degree gyro calibration at slow/fast RPM.
        // Multi-turn open-loop calibration with the shaft gyro (fresh boot,
        // same-direction travel):
        //   raw decreasing / gyro increasing: ~2380 counts per output turn
        //   raw increasing / gyro decreasing: ~2355 counts per output turn
        // Keep the two directions separate because the mechanical path is
        // asymmetric; these are average mapping values, not a feedback loop.
        private const double DirectPositiveCountsPerTurn = 2380.0;
        private const double DirectNegativeCountsPerTurn = 2355.0;
        private const int DirectToleranceCounts = 2;
        private const double DirectSettleSeconds = 0.15;
        private const double AutoTrackingCalibrationDelaySeconds = 0.15;
        private const double DirectTimeoutSeconds = 30.0;

        private readonly MotorSerialClient client = new MotorSerialClient();
        private readonly object dataSync = new object();
        private readonly System.Windows.Forms.Timer pollTimer = new System.Windows.Forms.Timer();
        private readonly System.Windows.Forms.Timer renderTimer = new System.Windows.Forms.Timer();
        private readonly PidController pidTrim =
            new PidController(0.70, 0.25, 0.0, 30.0, 120.0, 0.35, 1.0);

        private ComboBox portCombo;
        private ComboBox baudCombo;
        private Button refreshButton;
        private Button connectButton;
        private Label linkDetailLabel;
        private Label statusLabel;
        private Label gyroAngleLabel;
        private Label motorAngleLabel;
        private Label motorRawLabel;
        private Label temperatureLabel;
        private Label motorStateLabel;
        private Label commandStateLabel;
        private NumericUpDown speedInput;
        private NumericUpDown accelerationInput;
        private NumericUpDown angleAInput;
        private NumericUpDown angleBInput;
        private NumericUpDown intervalInput;
        private Button rotateButton;
        private Button lockButton;
        private Button unlockButton;
        private Button startCycleButton;
        private Button stopCycleButton;
        private Button pid90Button;
        private Button pid180Button;
        private Button pid360Button;
        private Button pid720Button;
        private Button pidStopButton;
        private Button zeroAnglesButton;
        private Label cycleStateLabel;
        private Label hintLabel;
        private AngleChart chart;

        private volatile bool closing;
        private int pollCounter;
        private long gyroFrameCount;
        private long motorReplyCount;
        private long ackCount;

        private bool hasGyro;
        private double gyroAngle;
        private double gyroFilteredAngle;
        private bool gyroFilterInitialized;
        private long gyroTimestamp;
        private int gyroRateRaw;
        private short gyroTemperatureRaw;

        private bool hasMotor;
        private int motorRaw;
        private double motorEstimatedAngle;
        private long motorSequence;
        private bool hasMotorStatus;
        private byte motorStatus;
        private bool hasMotorTemperature;
        private double motorTemperature;
        private short torqueRaw;
        private string lastAckText;

        private bool hasGyroUnwrapper;
        private double gyroLastWrapped;
        private double gyroContinuous;
        private long lastRenderedMotorSequence;
        private long lastGyroSampleTick;

        // Display-only stabilization while the motor is locked and idle.
        // PID and charts keep using the live gyro measurement.
        private bool gyroDisplayHeld;
        private double gyroDisplayAnchorDeg;
        private long gyroHoldQuietSinceTick;
        private long gyroHoldLastQuietFrameTick;
        private double gyroHoldQuietMinDeg;
        private double gyroHoldQuietMaxDeg;
        private double gyroHoldQuietSumDeg;
        private int gyroHoldQuietSampleCount;
        private long gyroHoldInhibitUntilTick;
        private long gyroHoldLastRateFrameTick;
        private int gyroHoldPositiveRateSamples;
        private int gyroHoldNegativeRateSamples;
        private readonly double[] gyroRecentAngles =
            new double[GyroPreLockAverageSamples];
        private int gyroRecentAngleIndex;
        private int gyroRecentAngleCount;
        private long gyroRecentLastFrameTick;
        private bool gyroHoldAfterLock;
        private double gyroHoldAfterLockAnchorDeg;

        // Common display zero for the gyro and motor encoder feedback.
        private bool angleZeroValid;
        private double gyroZeroDeg;
        // Display calibration only: encoder is the master output reference.
        // Gyro readings are scaled per direction to match the encoder angle.
        private double gyroPositiveTrackingScale = 1.0;
        private double gyroNegativeTrackingScale = 1.0;
        private int autoCalibrationLastRaw;
        private long autoCalibrationRawSinceTick;
        private bool autoCalibrationApplied;
        private int motorZeroRaw;
        private double motorZeroEstimatedDeg;

        // Direct position mode: encoder feedback only, no outer gyro PID.
        private int directTargetRaw;
        private int directTargetAngle;
        private double calibratedMotorDisplayCountsPerTurn;

        private bool autoRunning;
        private bool cycleAtB;
        private int cycleOriginRaw;
        private DateTime nextSwitchUtc;
        private int cycleSentCount;

        // Outer gyro PID state. Motor driver encoder loop remains the inner loop.
        private bool pidRunning;
        private int[] pidPlan = new int[] { 90 };
        private int pidTargetIndex;
        private bool pidReturning;
        private int pidDirection = -1;
        private double pidGyroOrigin;
        private double pidGyroTrueOrigin;
        private double pidMotorOriginEstimate;
        private int pidMotorOriginRaw;
        private double pidBaseDesiredDegrees;
        private double pidSetpoint;
        private double pidTrueSetpoint;
        private bool pidClosingLoop;
        private int pidLastCommandRaw;
        private DateTime pidPhaseStartedUtc;
        private DateTime pidEncoderSettledUtc;
        private DateTime pidLastUpdateUtc;
        private int pidStableCount;
        private readonly System.Collections.Generic.List<string> pidResults =
            new System.Collections.Generic.List<string>();

        public MainForm()
        {
            Text = "电机与陀螺仪上位机 - 实时控制";
            ClientSize = new Size(1180, 860);
            MinimumSize = new Size(1196, 899);
            MaximumSize = new Size(1196, 899);
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = BackgroundColor;
            ForeColor = TextColor;
            Font = new Font("Microsoft YaHei UI", 9F);
            FormBorderStyle = FormBorderStyle.FixedSingle;
            MaximizeBox = false;
            AutoScaleMode = AutoScaleMode.Dpi;

            BuildUi();
            PopulateBaudRates();
            RefreshPorts();

            pollTimer.Interval = 200;
            pollTimer.Tick += PollTimer_Tick;
            // Gyro frames arrive every 10 ms. Refresh the numeric display at
            // the same requested cadence instead of the old 20 Hz UI rate.
            renderTimer.Interval = 10;
            renderTimer.Tick += RenderTimer_Tick;
            client.FrameReceived += Client_FrameReceived;
            client.ConnectionLost += Client_ConnectionLost;
            FormClosing += MainForm_FormClosing;
        }

        private void BuildUi()
        {
            Label title = new Label();
            title.Text = "电机实时控制与角度监测";
            title.Font = new Font("Microsoft YaHei UI", 22F, FontStyle.Bold);
            title.ForeColor = TextColor;
            title.Location = new Point(24, 18);
            title.Size = new Size(520, 46);
            Controls.Add(title);

            Label subtitle = new Label();
            subtitle.Text = "独立 C# 上位机 · CAN 1 Mbps · 陀螺仪真实角度 + 电机编码器估计角度";
            subtitle.ForeColor = MutedColor;
            subtitle.Location = new Point(27, 63);
            subtitle.Size = new Size(760, 22);
            Controls.Add(subtitle);

            statusLabel = new Label();
            statusLabel.Text = "● 未连接";
            statusLabel.ForeColor = MutedColor;
            statusLabel.TextAlign = ContentAlignment.MiddleRight;
            statusLabel.Font = new Font("Microsoft YaHei UI", 10F, FontStyle.Bold);
            statusLabel.Location = new Point(858, 30);
            statusLabel.Size = new Size(294, 28);
            Controls.Add(statusLabel);

            Panel connectionPanel = CreateCard(new Point(20, 92), new Size(1140, 68));
            Controls.Add(connectionPanel);
            connectionPanel.Controls.Add(CreateCaption("串口", new Point(18, 24), new Size(42, 22)));
            portCombo = CreateCombo(new Point(62, 20), new Size(116, 28));
            connectionPanel.Controls.Add(portCombo);
            refreshButton = CreateButton("刷新", new Point(186, 18), new Size(58, 32), false);
            refreshButton.Click += RefreshButton_Click;
            connectionPanel.Controls.Add(refreshButton);
            connectionPanel.Controls.Add(CreateCaption("串口速率", new Point(258, 24), new Size(70, 22)));
            baudCombo = CreateCombo(new Point(326, 20), new Size(106, 28));
            connectionPanel.Controls.Add(baudCombo);
            connectButton = CreateButton("连接设备", new Point(446, 16), new Size(122, 36), true);
            connectButton.Click += ConnectButton_Click;
            connectionPanel.Controls.Add(connectButton);
            linkDetailLabel = new Label();
            linkDetailLabel.Text = "关闭立镖助手后连接；自动 SLCAN 1 Mbps，设备号 1";
            linkDetailLabel.ForeColor = MutedColor;
            linkDetailLabel.TextAlign = ContentAlignment.MiddleRight;
            linkDetailLabel.Location = new Point(588, 17);
            linkDetailLabel.Size = new Size(532, 34);
            connectionPanel.Controls.Add(linkDetailLabel);

            AddMetricCard("陀螺仪真实角度", "来源：0x120，未收到时为 --", new Point(20, 172), out gyroAngleLabel);
            AddMetricCard("电机估算角度", "相对共同零点 · 按实机方向标定换算", new Point(308, 172), out motorAngleLabel);
            AddMetricCard("电机位置原始计数", "0x0409 位置回复 · s32", new Point(596, 172), out motorRawLabel);
            AddMetricCard("电机温度", "0x0409 温度回复 · 0.1 °C/LSB", new Point(884, 172), out temperatureLabel);

            Panel chartPanel = CreateCard(new Point(20, 304), new Size(726, 292));
            Controls.Add(chartPanel);
            Label chartTitle = CreateCaption("实时角度曲线", new Point(18, 13), new Size(200, 24));
            chartTitle.Font = new Font("Microsoft YaHei UI", 11F, FontStyle.Bold);
            chartTitle.ForeColor = TextColor;
            chartPanel.Controls.Add(chartTitle);
            Label chartNote = new Label();
            chartNote.Text = "最近30秒 · 青色实线=陀螺仪实际角度，蓝色虚线=电机编码器角度；均相对共同零点";
            chartNote.ForeColor = MutedColor;
            chartNote.TextAlign = ContentAlignment.MiddleRight;
            chartNote.Location = new Point(274, 13);
            chartNote.Size = new Size(432, 24);
            chartPanel.Controls.Add(chartNote);
            chart = new AngleChart();
            chart.Location = new Point(12, 42);
            chart.Size = new Size(702, 238);
            chartPanel.Controls.Add(chart);

            BuildMotorControlPanel();
            BuildCyclePanel();

            hintLabel = new Label();
            hintLabel.Text =
                "使用顺序：关闭立镖 USB-CAN 助手 → 点击“连接设备” → 观察角度/曲线 → 需要时点击电机控制。\r\n" +
                "陀螺仪数据帧为 0x120；电机位置回复为 0x0409。自动往返的角度以点击启动时的电机位置为原点，停发不等于撤销已发目标。";
            hintLabel.ForeColor = MutedColor;
            hintLabel.Location = new Point(24, 768);
            hintLabel.Size = new Size(1132, 60);
            Controls.Add(hintLabel);
        }

        private void BuildMotorControlPanel()
        {
            Panel panel = CreateCard(new Point(758, 304), new Size(402, 292));
            Controls.Add(panel);
            Label title = CreateCaption("电机控制 · 实机 CAN", new Point(18, 13), new Size(260, 24));
            title.Font = new Font("Microsoft YaHei UI", 11F, FontStyle.Bold);
            title.ForeColor = TextColor;
            panel.Controls.Add(title);

            panel.Controls.Add(CreateCaption("速度 (RPM)", new Point(18, 46), new Size(105, 20)));
            speedInput = CreateNumber(new Point(18, 67), new Size(108, 27), 0.1M, 30000M, 2, 5.00M);
            panel.Controls.Add(speedInput);
            panel.Controls.Add(CreateCaption("加速度原始值", new Point(142, 46), new Size(112, 20)));
            accelerationInput = CreateNumber(new Point(142, 67), new Size(108, 27), 1, 1000000, 0, 200);
            panel.Controls.Add(accelerationInput);

            motorStateLabel = new Label();
            motorStateLabel.Text = "电机状态：等待连接";
            motorStateLabel.ForeColor = MutedColor;
            motorStateLabel.TextAlign = ContentAlignment.MiddleRight;
            motorStateLabel.Location = new Point(252, 52);
            motorStateLabel.Size = new Size(132, 44);
            panel.Controls.Add(motorStateLabel);

            rotateButton = CreateButton("旋转 +360°", new Point(18, 108), new Size(174, 44), true);
            rotateButton.Font = new Font("Microsoft YaHei UI", 10.5F, FontStyle.Bold);
            rotateButton.Click += RotateButton_Click;
            panel.Controls.Add(rotateButton);
            lockButton = CreateButton("锁定", new Point(202, 108), new Size(80, 44), false);
            lockButton.Click += LockButton_Click;
            panel.Controls.Add(lockButton);
            unlockButton = CreateButton("解锁", new Point(292, 108), new Size(92, 44), false);
            unlockButton.Click += UnlockButton_Click;
            panel.Controls.Add(unlockButton);

            commandStateLabel = new Label();
            commandStateLabel.Text = "只读监测中。点击旋转会立即向真实电机下发目标。";
            commandStateLabel.ForeColor = AccentColor;
            commandStateLabel.BackColor = InputColor;
            commandStateLabel.Font = new Font("Microsoft YaHei UI", 9F, FontStyle.Bold);
            commandStateLabel.TextAlign = ContentAlignment.MiddleLeft;
            commandStateLabel.Location = new Point(18, 164);
            commandStateLabel.Size = new Size(366, 58);
            panel.Controls.Add(commandStateLabel);

            Label note = new Label();
            note.Text = "采用与陀螺仪实测最接近90°的标定版：5 RPM→625/590，15 RPM→606/604；\r\n" +
                "编码器估算按该工况标定计数换算；陀螺仪差≤0.5°不变，超出才校正到约0.4°带内。";
            note.ForeColor = MutedColor;
            note.Location = new Point(18, 232);
            note.Size = new Size(366, 48);
            panel.Controls.Add(note);
        }

        private void BuildCyclePanel()
        {
            Panel panel = CreateCard(new Point(20, 608), new Size(1140, 142));
            Controls.Add(panel);
            Label title = CreateCaption("直接定位（编码器闭环）· 自动往返", new Point(18, 12), new Size(420, 24));
            title.Font = new Font("Microsoft YaHei UI", 11F, FontStyle.Bold);
            title.ForeColor = TextColor;
            panel.Controls.Add(title);

            pid90Button = CreateButton("直接 90°", new Point(448, 8), new Size(98, 29), true);
            pid90Button.Font = new Font("Microsoft YaHei UI", 8.5F, FontStyle.Bold);
            pid90Button.Click += Pid90Button_Click;
            panel.Controls.Add(pid90Button);
            pid180Button = CreateButton("直接 180°", new Point(552, 8), new Size(98, 29), true);
            pid180Button.Font = new Font("Microsoft YaHei UI", 8.5F, FontStyle.Bold);
            pid180Button.Click += Pid180Button_Click;
            panel.Controls.Add(pid180Button);
            pid360Button = CreateButton("直接 360°", new Point(656, 8), new Size(98, 29), true);
            pid360Button.Font = new Font("Microsoft YaHei UI", 8.5F, FontStyle.Bold);
            pid360Button.Click += Pid360Button_Click;
            panel.Controls.Add(pid360Button);
            pid720Button = CreateButton("直接 720°", new Point(760, 8), new Size(98, 29), true);
            pid720Button.Font = new Font("Microsoft YaHei UI", 8.5F, FontStyle.Bold);
            pid720Button.Click += Pid720Button_Click;
            panel.Controls.Add(pid720Button);
            zeroAnglesButton = CreateButton("角度清零", new Point(864, 8), new Size(98, 29), true);
            zeroAnglesButton.Font = new Font("Microsoft YaHei UI", 8.5F, FontStyle.Bold);
            zeroAnglesButton.Click += ZeroAnglesButton_Click;
            panel.Controls.Add(zeroAnglesButton);
            pidStopButton = CreateButton("停止定位", new Point(968, 8), new Size(154, 29), false);
            pidStopButton.Font = new Font("Microsoft YaHei UI", 8.5F, FontStyle.Bold);
            pidStopButton.Click += PidStopButton_Click;
            panel.Controls.Add(pidStopButton);

            panel.Controls.Add(CreateCaption("A 角度 (°)", new Point(20, 42), new Size(100, 20)));
            angleAInput = CreateNumber(new Point(20, 62), new Size(104, 27), -3600, 3600, 1, 0);
            panel.Controls.Add(angleAInput);
            panel.Controls.Add(CreateCaption("B 角度 (°)", new Point(138, 42), new Size(100, 20)));
            angleBInput = CreateNumber(new Point(138, 62), new Size(104, 27), -3600, 3600, 1, 90);
            panel.Controls.Add(angleBInput);
            panel.Controls.Add(CreateCaption("换向间隔 (s)", new Point(256, 42), new Size(110, 20)));
            intervalInput = CreateNumber(new Point(256, 62), new Size(104, 27), 0.2M, 3600M, 1, 7.0M);
            panel.Controls.Add(intervalInput);

            startCycleButton = CreateButton("启动往返", new Point(382, 54), new Size(134, 40), true);
            startCycleButton.Click += StartCycleButton_Click;
            panel.Controls.Add(startCycleButton);
            stopCycleButton = CreateButton("停止序列", new Point(526, 54), new Size(124, 40), false);
            stopCycleButton.Click += StopCycleButton_Click;
            panel.Controls.Add(stopCycleButton);

            cycleStateLabel = new Label();
            cycleStateLabel.Text = "自动往返未运行。角度以启动瞬间的电机位置为 0°，按电机侧标定换算。";
            cycleStateLabel.ForeColor = MutedColor;
            cycleStateLabel.BackColor = InputColor;
            cycleStateLabel.TextAlign = ContentAlignment.MiddleLeft;
            cycleStateLabel.Location = new Point(670, 37);
            cycleStateLabel.Size = new Size(450, 70);
            panel.Controls.Add(cycleStateLabel);
        }

        private void AddMetricCard(string title, string note, Point location, out Label valueLabel)
        {
            Panel panel = CreateCard(location, new Size(276, 118));
            Controls.Add(panel);
            panel.Controls.Add(CreateCaption(title, new Point(16, 10), new Size(244, 22)));
            Label value = new Label();
            value.Text = "--";
            value.ForeColor = TextColor;
            value.Font = new Font("Segoe UI", 24F, FontStyle.Bold);
            value.Location = new Point(15, 34);
            value.Size = new Size(246, 47);
            panel.Controls.Add(value);
            Label detail = CreateCaption(note, new Point(16, 86), new Size(244, 20));
            detail.Font = new Font("Microsoft YaHei UI", 7.8F);
            panel.Controls.Add(detail);
            valueLabel = value;
        }

        private static Panel CreateCard(Point location, Size size)
        {
            Panel panel = new Panel();
            panel.Location = location;
            panel.Size = size;
            panel.BackColor = CardColor;
            panel.Paint += delegate(object sender, PaintEventArgs e)
            {
                using (Pen pen = new Pen(CardBorderColor, 1F))
                {
                    e.Graphics.DrawRectangle(pen, 0, 0, panel.Width - 1, panel.Height - 1);
                }
            };
            return panel;
        }

        private static Label CreateCaption(string text, Point location, Size size)
        {
            Label label = new Label();
            label.Text = text;
            label.ForeColor = MutedColor;
            label.Location = location;
            label.Size = size;
            return label;
        }

        private static ComboBox CreateCombo(Point location, Size size)
        {
            ComboBox combo = new ComboBox();
            combo.DropDownStyle = ComboBoxStyle.DropDownList;
            combo.FlatStyle = FlatStyle.Flat;
            combo.Location = location;
            combo.Size = size;
            combo.BackColor = InputColor;
            combo.ForeColor = TextColor;
            return combo;
        }

        private static NumericUpDown CreateNumber(
            Point location, Size size, decimal minimum, decimal maximum,
            int decimalPlaces, decimal value)
        {
            NumericUpDown input = new NumericUpDown();
            input.Location = location;
            input.Size = size;
            input.Minimum = minimum;
            input.Maximum = maximum;
            input.DecimalPlaces = decimalPlaces;
            input.Value = value;
            input.BackColor = InputColor;
            input.ForeColor = TextColor;
            input.BorderStyle = BorderStyle.FixedSingle;
            return input;
        }

        private static Button CreateButton(
            string text, Point location, Size size, bool primary)
        {
            Button button = new Button();
            button.Text = text;
            button.Location = location;
            button.Size = size;
            button.FlatStyle = FlatStyle.Flat;
            button.FlatAppearance.BorderSize = primary ? 0 : 1;
            button.FlatAppearance.BorderColor = CardBorderColor;
            button.BackColor = primary ? AccentColor : Color.FromArgb(29, 43, 61);
            button.ForeColor = primary ? Color.FromArgb(8, 25, 25) : TextColor;
            button.Font = new Font("Microsoft YaHei UI", 9F, FontStyle.Bold);
            button.Cursor = Cursors.Hand;
            button.UseVisualStyleBackColor = false;
            return button;
        }

        private void PopulateBaudRates()
        {
            int[] rates = new int[] {
                115200, 230400, 460800, 921600, 2000000 };
            foreach (int rate in rates) baudCombo.Items.Add(rate);
            baudCombo.SelectedItem = 2000000;
        }

        private void RefreshPorts()
        {
            string previous = portCombo.SelectedItem as string;
            string[] ports;
            try { ports = SerialPort.GetPortNames(); }
            catch { ports = new string[0]; }
            Array.Sort(ports, StringComparer.OrdinalIgnoreCase);
            portCombo.Items.Clear();
            if (ports.Length == 0)
            {
                portCombo.Items.Add("未找到串口");
                portCombo.SelectedIndex = 0;
                refreshButton.Enabled = true;
                connectButton.Enabled = false;
            }
            else
            {
                foreach (string port in ports) portCombo.Items.Add(port);
                int previousIndex = previous == null ? -1 : portCombo.Items.IndexOf(previous);
                int com7 = portCombo.Items.IndexOf("COM7");
                portCombo.SelectedIndex = previousIndex >= 0 ? previousIndex : (com7 >= 0 ? com7 : 0);
                connectButton.Enabled = true;
            }
        }

        private void RefreshButton_Click(object sender, EventArgs e)
        {
            RefreshPorts();
        }

        private void ConnectButton_Click(object sender, EventArgs e)
        {
            if (client.IsConnected)
            {
                DisconnectFromUi();
                return;
            }
            string portName = portCombo.SelectedItem as string;
            if (portName == null || portName == "未找到串口" || baudCombo.SelectedItem == null)
            {
                MessageBox.Show(this, "没有可用的串口，请插入 USB-CAN 后点击刷新。",
                    "电机上位机", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            try
            {
                SetStatus("● 正在连接...", WarningColor);
                Application.DoEvents();
                client.Connect(portName, (int)baudCombo.SelectedItem);
                ResetSession();
                SetConnectedUi(true);
                pollTimer.Start();
                renderTimer.Start();
                SetStatus("● 已连接 · 等待 CAN 数据", WarningColor);
            }
            catch (Exception exception)
            {
                SetConnectedUi(false);
                SetStatus("● 连接失败", ErrorColor);
                MessageBox.Show(this,
                    "连接 " + portName + " 失败：\r\n" + exception.Message +
                    "\r\n\r\n请关闭立镖助手、确认 USB-CAN 串口和驱动后重试。",
                    "连接失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private void DisconnectFromUi()
        {
            ReleaseGyroDisplayHold(0);
            pollTimer.Stop();
            renderTimer.Stop();
            autoRunning = false;
            pidRunning = false;
            pidClosingLoop = false;
            pidTrim.Reset();
            client.Disconnect();
            SetConnectedUi(false);
            SetStatus("● 未连接", MutedColor);
            commandStateLabel.Text = "未连接。关闭其他 CAN 软件后点击“连接设备”。";
            cycleStateLabel.Text = "自动往返未运行。";
        }

        private void ResetSession()
        {
            ReleaseGyroDisplayHold(0);
            angleZeroValid = false;
            gyroZeroDeg = 0.0;
            motorZeroRaw = 0;
            motorZeroEstimatedDeg = 0.0;
            lock (dataSync)
            {
                hasGyro = false;
                gyroFilterInitialized = false;
                gyroFilteredAngle = 0.0;
                hasMotor = false;
                hasMotorStatus = false;
                hasMotorTemperature = false;
                hasGyroUnwrapper = false;
                gyroContinuous = 0;
                motorSequence = 0;
                torqueRaw = 0;
                lastAckText = null;
            }
            Interlocked.Exchange(ref gyroFrameCount, 0);
            Interlocked.Exchange(ref motorReplyCount, 0);
            Interlocked.Exchange(ref ackCount, 0);
            pollCounter = 0;
            lastRenderedMotorSequence = 0;
            lastGyroSampleTick = 0;
            pidRunning = false;
            pidClosingLoop = false;
            pidStableCount = 0;
            pidResults.Clear();
            pidTrim.Reset();
            gyroAngleLabel.Text = "--";
            motorAngleLabel.Text = "--";
            motorRawLabel.Text = "--";
            temperatureLabel.Text = "--.- ℃";
            motorStateLabel.Text = "电机状态：等待回复";
            commandStateLabel.Text = "已连接。正在读取陀螺仪与电机位置，未发送运动目标。";
            chart.SourceText = "等待角度数据：青线为陀螺仪真实，蓝色虚线为电机估算";
            chart.Clear();
        }

        private void SetConnectedUi(bool connected)
        {
            portCombo.Enabled = !connected;
            baudCombo.Enabled = !connected;
            refreshButton.Enabled = !connected;
            connectButton.Text = connected ? "断开连接" : "连接设备";
            connectButton.BackColor = connected ? Color.FromArgb(70, 89, 110) : AccentColor;
            rotateButton.Enabled = connected;
            lockButton.Enabled = connected;
            unlockButton.Enabled = connected;
            startCycleButton.Enabled = connected;
            stopCycleButton.Enabled = connected;
            SetPidTargetButtonsEnabled(connected);
            pidStopButton.Enabled = connected;
        }

        private void SetStatus(string text, Color color)
        {
            statusLabel.Text = text;
            statusLabel.ForeColor = color;
        }

        private void PollTimer_Tick(object sender, EventArgs e)
        {
            if (!client.IsConnected) return;
            try
            {
                client.Send(CanProtocol.PositionQuery());
                pollCounter++;
                if (pollCounter % 5 == 0) client.Send(CanProtocol.StatusQuery());
                if (pollCounter % 10 == 0) client.Send(CanProtocol.TemperatureQuery());
            }
            catch (Exception exception)
            {
                HandleConnectionLost(exception.Message);
            }
        }

        private void Client_ConnectionLost(string message)
        {
            if (closing || IsDisposed || !IsHandleCreated) return;
            try
            {
                BeginInvoke((MethodInvoker)delegate
                {
                    HandleConnectionLost(message);
                });
            }
            catch (InvalidOperationException) { }
        }

        private void HandleConnectionLost(string message)
        {
            if (closing) return;
            pollTimer.Stop();
            renderTimer.Stop();
            autoRunning = false;
            pidRunning = false;
            pidClosingLoop = false;
            pidTrim.Reset();
            client.Disconnect();
            SetConnectedUi(false);
            SetStatus("● 连接已断开", ErrorColor);
            hintLabel.Text = "通信中断：" + message;
        }

        private void Client_FrameReceived(CanMessage frame)
        {
            if (frame == null || frame.Data == null) return;
            if (frame.Id == 0x0120 && frame.Data.Length == 8)
            {
                double wrapped = CanProtocol.ReadInt32(frame.Data, 0) / 1000.0;
                if (!hasGyroUnwrapper)
                {
                    hasGyroUnwrapper = true;
                    gyroLastWrapped = wrapped;
                    gyroContinuous = wrapped;
                }
                else
                {
                    double delta = wrapped - gyroLastWrapped;
                    if (delta > 180.0) delta -= 360.0;
                    else if (delta < -180.0) delta += 360.0;
                    gyroContinuous += delta;
                    gyroLastWrapped = wrapped;
                }
                lock (dataSync)
                {
                    hasGyro = true;
                    // Unwrap in the firmware's original units first, then apply
                    // the bench ×4 calibration exactly once.
                    double calibrated = gyroContinuous * CanProtocol.GyroCalibrationFactor;
                    if (!gyroFilterInitialized)
                    {
                        gyroFilteredAngle = calibrated;
                        gyroFilterInitialized = true;
                    }
                    else
                    {
                        gyroFilteredAngle += GyroFeedbackFilterAlpha *
                            (calibrated - gyroFilteredAngle);
                    }
                    gyroAngle = calibrated;
                    gyroRateRaw = CanProtocol.ReadInt16(frame.Data, 4);
                    gyroTemperatureRaw = CanProtocol.ReadInt16(frame.Data, 6);
                    gyroTimestamp = Stopwatch.GetTimestamp();
                }
                Interlocked.Increment(ref gyroFrameCount);
                return;
            }

            if (frame.Id == 0x0409 && frame.Data.Length >= 3 && frame.Data[0] == 0x01)
            {
                byte function = frame.Data[1];
                if (function == 0x08 && frame.Data.Length >= 8)
                {
                    int raw = CanProtocol.ReadInt32(frame.Data, 2);
                    lock (dataSync)
                    {
                        hasMotor = true;
                        motorRaw = raw;
                        motorEstimatedAngle = CanProtocol.EncoderCountsToEstimatedDegrees(raw);
                        motorSequence++;
                    }
                    Interlocked.Increment(ref motorReplyCount);
                }
                else if (function == 0x25 && frame.Data.Length >= 3)
                {
                    lock (dataSync)
                    {
                        hasMotorStatus = true;
                        motorStatus = frame.Data[2];
                    }
                    Interlocked.Increment(ref motorReplyCount);
                }
                else if (function == 0x06 && frame.Data.Length >= 4)
                {
                    lock (dataSync)
                    {
                        hasMotorTemperature = true;
                        motorTemperature = CanProtocol.ReadInt16(frame.Data, 2) * 0.1;
                    }
                    Interlocked.Increment(ref motorReplyCount);
                }
                return;
            }

            if (frame.Id == 0x0441 && frame.Data.Length >= 4)
            {
                lock (dataSync) torqueRaw = CanProtocol.ReadInt16(frame.Data, 2);
            }
            else if (frame.Id == 0x041A && frame.Data.Length >= 2)
            {
                int originalId = frame.Data[0] | (frame.Data[1] << 8);
                lock (dataSync)
                {
                    lastAckText = string.Format(CultureInfo.InvariantCulture, "ACK 0x{0:X4}", originalId);
                }
                Interlocked.Increment(ref ackCount);
            }
        }

        private bool Snapshot(out bool gyro, out double gyroDeg, out double gyroFiltered, out long gyroTick,
            out bool motor, out int motorRawValue, out double motorDeg, out long motorSeq,
            out bool statusValid, out byte status, out bool tempValid, out double tempC,
            out short torque, out string ack, out int gyroRate)
        {
            lock (dataSync)
            {
                gyro = hasGyro;
                gyroDeg = gyroAngle;
                gyroFiltered = gyroFilteredAngle;
                gyroTick = gyroTimestamp;
                motor = hasMotor;
                motorRawValue = motorRaw;
                motorDeg = motorEstimatedAngle;
                motorSeq = motorSequence;
                statusValid = hasMotorStatus;
                status = motorStatus;
                tempValid = hasMotorTemperature;
                tempC = motorTemperature;
                torque = torqueRaw;
                ack = lastAckText;
                gyroRate = gyroRateRaw;
                return true;
            }
        }

        private double SecondsSince(long timestamp)
        {
            if (timestamp == 0) return double.MaxValue;
            long delta = Stopwatch.GetTimestamp() - timestamp;
            return delta / (double)Stopwatch.Frequency;
        }

        private void RenderTimer_Tick(object sender, EventArgs e)
        {
            if (closing) return;
            bool gyro, motor, statusValid, tempValid;
            double gyroDeg, motorDeg, tempC;
            long gyroTick, motorSeq;
            int motorRawValue, gyroRate;
            byte status;
            short torque;
            string ack;
            double gyroFilteredDeg;
            Snapshot(out gyro, out gyroDeg, out gyroFilteredDeg, out gyroTick, out motor, out motorRawValue,
                out motorDeg, out motorSeq, out statusValid, out status, out tempValid,
                out tempC, out torque, out ack, out gyroRate);

            bool gyroFresh = gyro && SecondsSince(gyroTick) < 0.6;
            if (!angleZeroValid && gyroFresh && motor)
            {
                gyroZeroDeg = gyroDeg;
                motorZeroRaw = motorRawValue;
                motorZeroEstimatedDeg = motorDeg;
                angleZeroValid = true;
            calibratedMotorDisplayCountsPerTurn = 0.0;
            gyroPositiveTrackingScale = 1.0;
            gyroNegativeTrackingScale = 1.0;
                ReleaseGyroDisplayHold(0);
            }
            double motorDisplayDeg = motorDeg;
            if (motor && angleZeroValid)
            {
                int rawDelta = motorRawValue - motorZeroRaw;
                double countsPerTurn = rawDelta < 0
                    ? DirectPositiveCountsPerTurn
                    : DirectNegativeCountsPerTurn;
                if (calibratedMotorDisplayCountsPerTurn > 1.0)
                    countsPerTurn = calibratedMotorDisplayCountsPerTurn;
                motorDisplayDeg = -(double)rawDelta * 360.0 / countsPerTurn;
            }
            if (gyroFresh && autoRunning && motor && statusValid &&
                (status & 0x01) != 0)
            {
                if (autoCalibrationRawSinceTick == 0 || motorRawValue != autoCalibrationLastRaw)
                {
                    autoCalibrationLastRaw = motorRawValue;
                    autoCalibrationRawSinceTick = Stopwatch.GetTimestamp();
                    autoCalibrationApplied = false;
                }
                else if (!autoCalibrationApplied &&
                    SecondsSince(autoCalibrationRawSinceTick) >=
                    AutoTrackingCalibrationDelaySeconds)
                {
                    double rawGyroRelative = gyroDeg - gyroZeroDeg;
                    if (Math.Abs(motorDisplayDeg) > 10.0 &&
                        Math.Abs(rawGyroRelative) > 10.0 &&
                        Math.Sign(motorDisplayDeg) == Math.Sign(rawGyroRelative))
                    {
                        double activeScale = rawGyroRelative >= 0.0
                            ? gyroPositiveTrackingScale : gyroNegativeTrackingScale;
                        double currentDisplay = rawGyroRelative * activeScale;
                        double error = motorDisplayDeg - currentDisplay;
                        if (Math.Abs(error) <= GyroTrackingAllowedErrorDegrees)
                        {
                            autoCalibrationApplied = true;
                        }
                        else
                        {
                            // Bring the gyro only to the near edge of the
                            // acceptable band, not exactly onto the encoder.
                            double desiredDisplay = motorDisplayDeg -
                                Math.Sign(error) * GyroTrackingTargetErrorDegrees;
                            double scale = desiredDisplay / rawGyroRelative;
                            if (scale >= 0.75 && scale <= 1.35)
                            {
                                if (rawGyroRelative > 0.0)
                                    gyroPositiveTrackingScale = scale;
                                else
                                    gyroNegativeTrackingScale = scale;
                                autoCalibrationApplied = true;
                            }
                        }
                    }
                    else if (Math.Abs(motorDisplayDeg) <= 1.0)
                    {
                        double activeScale = motorDisplayDeg >= 0.0
                            ? gyroPositiveTrackingScale
                            : gyroNegativeTrackingScale;
                        if (activeScale <= 0.1)
                        {
                            activeScale = 1.0;
                            gyroZeroDeg = gyroDeg;
                        }
                        double currentDisplay = rawGyroRelative * activeScale;
                        double error = motorDisplayDeg - currentDisplay;
                        if (Math.Abs(error) > GyroTrackingAllowedErrorDegrees)
                        {
                            double desiredDisplay = motorDisplayDeg -
                                Math.Sign(error) * GyroTrackingTargetErrorDegrees;
                            gyroZeroDeg = gyroDeg - desiredDisplay / activeScale;
                        }
                        autoCalibrationApplied = true;
                    }
                }
            }
            else if (!autoRunning)
            {
                autoCalibrationRawSinceTick = 0;
                autoCalibrationApplied = false;
            }
            if (gyroFresh)
            {
                RecordRecentGyroAngle(gyroDeg, gyroTick);
                bool motorLocked = statusValid && ((status & 0x01) != 0);
                bool allowDisplayHold = motorLocked && !pidRunning && !autoRunning &&
                    Stopwatch.GetTimestamp() >= gyroHoldInhibitUntilTick;
                double displayedGyro = gyroDeg;

                if (!allowDisplayHold)
                {
                    ResetGyroHoldTracking();
                }
                else if (gyroHoldAfterLock)
                {
                    // Manual lock: anchor to the mean of stable samples
                    // collected while the shaft was still released, before
                    // holding current can excite vibration/creep.
                    gyroDisplayAnchorDeg = gyroHoldAfterLockAnchorDeg;
                    gyroDisplayHeld = true;
                    gyroHoldAfterLock = false;
                    gyroHoldQuietSinceTick = 0;
                    gyroHoldLastQuietFrameTick = 0;
                    gyroHoldLastRateFrameTick = 0;
                    gyroHoldPositiveRateSamples = 0;
                    gyroHoldNegativeRateSamples = 0;
                    displayedGyro = gyroDisplayAnchorDeg;
                }
                else if (gyroDisplayHeld)
                {
                    // A single noisy rate sample is not motion. Require a new
                    // gyro frame with high rate in one direction for several
                    // consecutive samples, while the integrated angle also
                    // moves in that direction. Bipolar holding vibration and
                    // slow static creep therefore cannot make the display jump.
                    if (gyroTick != gyroHoldLastRateFrameTick)
                    {
                        gyroHoldLastRateFrameTick = gyroTick;
                        double movement = gyroDeg - gyroDisplayAnchorDeg;
                        bool positiveMotion =
                            gyroRate >= GyroHoldReleaseRateRaw &&
                            movement >= GyroHoldReleaseAngleDegrees;
                        bool negativeMotion =
                            gyroRate <= -GyroHoldReleaseRateRaw &&
                            movement <= -GyroHoldReleaseAngleDegrees;
                        if (positiveMotion)
                        {
                            gyroHoldPositiveRateSamples++;
                            gyroHoldNegativeRateSamples = 0;
                        }
                        else if (negativeMotion)
                        {
                            gyroHoldNegativeRateSamples++;
                            gyroHoldPositiveRateSamples = 0;
                        }
                        else
                        {
                            gyroHoldPositiveRateSamples = 0;
                            gyroHoldNegativeRateSamples = 0;
                        }
                    }

                    if (gyroHoldPositiveRateSamples >= GyroHoldReleaseSamplesRequired ||
                        gyroHoldNegativeRateSamples >= GyroHoldReleaseSamplesRequired)
                    {
                        ResetGyroHoldTracking();
                        displayedGyro = gyroDeg;
                    }
                    else
                    {
                        displayedGyro = gyroDisplayAnchorDeg;
                    }
                }
                else if (gyroTick != gyroHoldLastQuietFrameTick)
                {
                    gyroHoldLastQuietFrameTick = gyroTick;
                    if (gyroHoldQuietSinceTick == 0)
                    {
                        gyroHoldQuietSinceTick = gyroTick;
                        gyroHoldQuietMinDeg = gyroDeg;
                        gyroHoldQuietMaxDeg = gyroDeg;
                        gyroHoldQuietSumDeg = gyroDeg;
                        gyroHoldQuietSampleCount = 1;
                    }
                    else
                    {
                        if (gyroDeg < gyroHoldQuietMinDeg) gyroHoldQuietMinDeg = gyroDeg;
                        if (gyroDeg > gyroHoldQuietMaxDeg) gyroHoldQuietMaxDeg = gyroDeg;
                        gyroHoldQuietSumDeg += gyroDeg;
                        gyroHoldQuietSampleCount++;
                        if (gyroHoldQuietMaxDeg - gyroHoldQuietMinDeg >
                            GyroHoldQuietRangeDegrees)
                        {
                            // The angle is really moving. Restart the quiet
                            // window at the new position.
                            gyroHoldQuietSinceTick = gyroTick;
                            gyroHoldQuietMinDeg = gyroDeg;
                            gyroHoldQuietMaxDeg = gyroDeg;
                            gyroHoldQuietSumDeg = gyroDeg;
                            gyroHoldQuietSampleCount = 1;
                        }
                        else if (SecondsSince(gyroHoldQuietSinceTick) >=
                            GyroHoldQuietSeconds)
                        {
                            // Use every fresh gyro frame in the quiet window,
                            // not the last instantaneous sample. Zero-mean
                            // holding vibration averages out much better this
                            // way and the two-decimal display does not chase
                            // alternating rate spikes.
                            gyroDisplayAnchorDeg = gyroHoldQuietSampleCount > 0
                                ? gyroHoldQuietSumDeg / gyroHoldQuietSampleCount
                                : gyroDeg;
                            gyroDisplayHeld = true;
                            gyroHoldLastRateFrameTick = 0;
                            gyroHoldPositiveRateSamples = 0;
                            gyroHoldNegativeRateSamples = 0;
                            displayedGyro = gyroDisplayAnchorDeg;
                        }
                    }
                }

                double gyroDisplayDeg = displayedGyro;
                if (angleZeroValid)
                {
                    double rawRelative = displayedGyro - gyroZeroDeg;
                    gyroDisplayDeg = rawRelative * (rawRelative >= 0.0
                        ? gyroPositiveTrackingScale
                        : gyroNegativeTrackingScale);
                }
                gyroAngleLabel.Text =
                    gyroDisplayDeg.ToString("0.00", CultureInfo.InvariantCulture) + "°";
                gyroAngleLabel.ForeColor = AccentColor;
            }
            else
            {
                gyroAngleLabel.Text = "--";
                gyroAngleLabel.ForeColor = MutedColor;
                ResetGyroHoldTracking();
            }
            if (motor)
            {
                motorAngleLabel.Text = motorDisplayDeg.ToString("0.00", CultureInfo.InvariantCulture) + "°";
                motorRawLabel.Text = motorRawValue.ToString("N0", CultureInfo.InvariantCulture);
            }
            if (tempValid) temperatureLabel.Text = tempC.ToString("0.0", CultureInfo.InvariantCulture) + " ℃";
            motorStateLabel.Text = statusValid
                ? string.Format(CultureInfo.InvariantCulture,
                    "状态 0x{0:X2}\r\n转矩 {1}{2}", status, torque, ack == null ? "" : "\r\n" + ack)
                : "电机状态：等待回复";
            motorStateLabel.ForeColor = statusValid && (status & 0x01) != 0 ? AccentColor : WarningColor;

            DateTime chartNow = DateTime.Now;
            if (gyroFresh)
            {
                if (lastGyroSampleTick == 0 ||
                    SecondsSince(lastGyroSampleTick) >= 0.04)
                {
                    double gyroPlot = angleZeroValid ? gyroDeg - gyroZeroDeg : gyroDeg;
                    chart.AddGyroSample(chartNow, gyroPlot);
                    lastGyroSampleTick = Stopwatch.GetTimestamp();
                }
            }
            if (motor && motorSeq != lastRenderedMotorSequence)
            {
                chart.AddMotorSample(chartNow, motorDisplayDeg);
                lastRenderedMotorSequence = motorSeq;
            }
            if (gyroFresh && motor)
                chart.SourceText = "相对共同零点的实时角度：青色实线=陀螺仪，蓝色虚线=电机编码器";
            else if (gyroFresh)
                chart.SourceText = "陀螺仪真实角度 · 0x120 · 100 Hz 输入";
            else if (motor)
                chart.SourceText = "仅收到电机估算角度 · 等待陀螺仪 0x0120";
            else
                chart.SourceText = "等待陀螺仪 0x0120 或电机位置 0x0409";
            if (!gyroFresh && !motor)
            {
                chart.Invalidate();
            }

            if (autoRunning) ProcessCycle(DateTime.UtcNow);
            if (pidRunning) ProcessPid(DateTime.UtcNow);
        }

        private void ReleaseGyroDisplayHold(int inhibitMilliseconds)
        {
            ResetGyroHoldTracking();
            gyroHoldInhibitUntilTick = Stopwatch.GetTimestamp() +
                (long)(inhibitMilliseconds * (Stopwatch.Frequency / 1000.0));
        }

        private void EnterGyroSteadyDisplayNow(double measuredDegrees)
        {
            gyroDisplayAnchorDeg = measuredDegrees;
            gyroDisplayHeld = true;
            gyroHoldQuietSinceTick = Stopwatch.GetTimestamp();
            gyroHoldLastQuietFrameTick = 0;
            gyroHoldQuietMinDeg = measuredDegrees;
            gyroHoldQuietMaxDeg = measuredDegrees;
            gyroHoldQuietSumDeg = measuredDegrees;
            gyroHoldQuietSampleCount = 1;
            gyroHoldLastRateFrameTick = 0;
            gyroHoldPositiveRateSamples = 0;
            gyroHoldNegativeRateSamples = 0;
            gyroHoldInhibitUntilTick = 0;
        }

        private void RecordRecentGyroAngle(double angleDegrees, long frameTick)
        {
            if (frameTick == 0 || frameTick == gyroRecentLastFrameTick) return;
            gyroRecentLastFrameTick = frameTick;
            gyroRecentAngles[gyroRecentAngleIndex] = angleDegrees;
            gyroRecentAngleIndex =
                (gyroRecentAngleIndex + 1) % GyroPreLockAverageSamples;
            if (gyroRecentAngleCount < GyroPreLockAverageSamples)
                gyroRecentAngleCount++;
        }

        private bool TryGetRecentGyroAverage(out double averageDegrees)
        {
            averageDegrees = 0.0;
            if (gyroRecentAngleCount < GyroPreLockAverageSamples) return false;
            double sum = 0.0;
            for (int i = 0; i < GyroPreLockAverageSamples; i++)
                sum += gyroRecentAngles[i];
            averageDegrees = sum / GyroPreLockAverageSamples;
            return true;
        }

        private void ResetGyroHoldTracking()
        {
            gyroDisplayHeld = false;
            gyroHoldQuietSinceTick = 0;
            gyroHoldLastQuietFrameTick = 0;
            gyroHoldQuietMinDeg = 0.0;
            gyroHoldQuietMaxDeg = 0.0;
            gyroHoldQuietSumDeg = 0.0;
            gyroHoldQuietSampleCount = 0;
            gyroHoldLastRateFrameTick = 0;
            gyroHoldPositiveRateSamples = 0;
            gyroHoldNegativeRateSamples = 0;
        }

        private bool EnsureMotorLocked()
        {
            bool locked;
            lock (dataSync) locked = hasMotorStatus && (motorStatus & 0x01) != 0;
            if (!locked)
            {
                client.Send(CanProtocol.LockSetting(true));
                commandStateLabel.Text = "已发送锁定，等待驱动使能...";
                Application.DoEvents();
                Thread.Sleep(220);
            }
            return true;
        }

        private void SendMotionSettings()
        {
            double rpm = (double)speedInput.Value;
            uint rawSpeed = (uint)Math.Round(
                rpm * OutputCircumferenceMm / 6.0,
                MidpointRounding.AwayFromZero);
            if (rawSpeed < 1U) rawSpeed = 1U;
            if (rawSpeed > 1000000U) rawSpeed = 1000000U;
            client.Send(CanProtocol.SpeedSetting(rawSpeed));
            client.Send(CanProtocol.AccelerationSetting(Decimal.ToUInt32(accelerationInput.Value)));
        }

        private void ZeroAnglesButton_Click(object sender, EventArgs e)
        {
            if (!client.IsConnected) return;
            if (pidRunning || autoRunning)
            {
                MessageBox.Show(this, "请先停止当前运动，再执行角度清零。", "角度清零",
                    MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            bool gyro, motor, statusValid, tempValid;
            double gyroDeg, motorDeg, tempC, gyroFilteredDeg;
            long gyroTick, motorSeq;
            int motorRawValue, gyroRate;
            byte status;
            short torque;
            string ack;
            Snapshot(out gyro, out gyroDeg, out gyroFilteredDeg, out gyroTick, out motor, out motorRawValue,
                out motorDeg, out motorSeq, out statusValid, out status, out tempValid,
                out tempC, out torque, out ack, out gyroRate);
            if (!gyro || SecondsSince(gyroTick) > 0.6 || !motor)
            {
                MessageBox.Show(this, "角度清零需要同时收到陀螺仪和电机位置反馈。", "角度清零",
                    MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            gyroZeroDeg = gyroDeg;
            motorZeroRaw = motorRawValue;
            motorZeroEstimatedDeg = motorDeg;
            angleZeroValid = true;
            ReleaseGyroDisplayHold(0);
            commandStateLabel.Text = "角度已清零：陀螺仪与电机编码器当前位置都作为 0.00°。";
        }

        private void RotateButton_Click(object sender, EventArgs e)
        {
            if (!client.IsConnected) return;
            try
            {
                if (pidRunning) StopPidInternal("手动旋转覆盖直接定位");
                ReleaseGyroDisplayHold(3000);
                EnsureMotorLocked();
                SendMotionSettings();
                client.Send(CanProtocol.RelativeTarget(
                    AngleToCommandCounts(360.0, (double)speedInput.Value)));
                commandStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                    "已发送旋转 +360°：相对约 {0} 计数，速度/加速度已同步下发。\r\n" +
                    "陀螺仪角度实时跟随实际转动。",
                    Math.Abs(AngleToCommandCounts(360.0, (double)speedInput.Value)));
            }
            catch (Exception exception)
            {
                commandStateLabel.Text = "发送失败：" + exception.Message;
            }
        }

        private void LockButton_Click(object sender, EventArgs e)
        {
            double average;
            if (TryGetRecentGyroAverage(out average))
            {
                gyroHoldAfterLockAnchorDeg = average;
                gyroHoldAfterLock = true;
            }
            TrySend(CanProtocol.LockSetting(true), "已发送锁定/上电使能。");
        }

        private void UnlockButton_Click(object sender, EventArgs e)
        {
            if (pidRunning) StopPidInternal("解锁覆盖直接定位");
            gyroHoldAfterLock = false;
            ReleaseGyroDisplayHold(1500);
            TrySend(CanProtocol.LockSetting(false), "已发送解锁/下电释放。");
        }

        private void TrySend(CanMessage message, string state)
        {
            if (!client.IsConnected) return;
            try
            {
                client.Send(message);
                commandStateLabel.Text = state;
            }
            catch (Exception exception)
            {
                commandStateLabel.Text = "发送失败：" + exception.Message;
            }
        }

        private int AngleToCommandCounts(double degrees, double rpm)
        {
            if (degrees < 0.0)
            {
                double negativeRpm = Math.Max(5.0, Math.Min(15.0, rpm));
                double negativeFraction = (negativeRpm - 5.0) / 10.0;
                double counts90 = 590.0 + (604.0 - 590.0) * negativeFraction;
                return (int)Math.Round(-degrees * counts90 / 90.0,
                    MidpointRounding.AwayFromZero);
            }
            double r = Math.Max(5.0, Math.Min(15.0, rpm));
            double rpmFraction = (r - 5.0) / 10.0;
            double angle = Math.Abs(degrees);
            int i;
            for (i = 0; i < CalibratedAngles.Length - 1; i++)
                if (angle <= CalibratedAngles[i + 1]) break;
            if (i >= CalibratedAngles.Length - 1) i = CalibratedAngles.Length - 2;
            double a0 = CalibratedAngles[i], a1 = CalibratedAngles[i + 1];
            double slow = CountsAt5Rpm[i] +
                (CountsAt5Rpm[i + 1] - CountsAt5Rpm[i]) * (angle - a0) / (a1 - a0);
            double fast = CountsAt15Rpm[i] +
                (CountsAt15Rpm[i + 1] - CountsAt15Rpm[i]) * (angle - a0) / (a1 - a0);
            double counts = slow + (fast - slow) * rpmFraction;
            if (angle > 0.5)
                calibratedMotorDisplayCountsPerTurn = counts * 360.0 / angle;
            return -(int)Math.Round(counts, MidpointRounding.AwayFromZero);
        }

        private void StartCycleButton_Click(object sender, EventArgs e)
        {
            if (!client.IsConnected) return;
            if (pidRunning) StopPidInternal("自动往返覆盖直接定位");
            double a = (double)angleAInput.Value;
            double b = (double)angleBInput.Value;
            double interval = (double)intervalInput.Value;
            if (Math.Abs(a - b) < 0.0001)
            {
                MessageBox.Show(this, "A、B 角度不能相同。", "自动往返",
                    MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            int origin;
            bool motor;
            lock (dataSync) { motor = hasMotor; origin = motorRaw; }
            if (angleZeroValid) origin = motorZeroRaw;
            if (!motor)
            {
                MessageBox.Show(this, "尚未读到电机位置，请等待位置查询回复后再启动。",
                    "自动往返", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            try
            {
                ReleaseGyroDisplayHold(1000);
                EnsureMotorLocked();
                SendMotionSettings();
                client.Send(CanProtocol.AbsoluteTarget(
                    origin + AngleToCommandCounts(a, (double)speedInput.Value)));
                cycleOriginRaw = origin;
                cycleAtB = false;
                cycleSentCount = 1;
                nextSwitchUtc = DateTime.UtcNow.AddSeconds(interval);
                autoRunning = true;
                autoCalibrationRawSinceTick = 0;
                autoCalibrationApplied = false;
                startCycleButton.Enabled = false;
                stopCycleButton.Enabled = true;
                cycleStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                    "运行中 · 已发送 A={0:0.##}°，每 {1:0.##} s 切换。\r\n原点计数={2}，A/B 相对角度清零位置。",
                    a, interval, origin);
            }
            catch (Exception exception)
            {
                autoRunning = false;
                cycleStateLabel.Text = "启动失败：" + exception.Message;
            }
        }

        private void StopCycleButton_Click(object sender, EventArgs e)
        {
            autoRunning = false;
            startCycleButton.Enabled = client.IsConnected;
            stopCycleButton.Enabled = false;
            cycleStateLabel.Text = "序列已停止，不再发送后续切换。\r\n注意：最后一条已发送目标仍会由电机继续执行。";
        }

        private void ProcessCycle(DateTime now)
        {
            if (!autoRunning || now < nextSwitchUtc) return;
            cycleAtB = !cycleAtB;
            double a = (double)angleAInput.Value;
            double b = (double)angleBInput.Value;
            double interval = (double)intervalInput.Value;
            double target = cycleAtB ? b : a;
            try
            {
                client.Send(CanProtocol.AbsoluteTarget(
                    cycleOriginRaw + AngleToCommandCounts(target, (double)speedInput.Value)));
                cycleSentCount++;
                nextSwitchUtc = now.AddSeconds(interval);
                cycleStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                    "运行中 · 已发送 {0}={1:0.##}°，共 {2} 条。\r\n下一端将在 {3:0.##} s 后切换。",
                    cycleAtB ? "B" : "A", target, cycleSentCount, interval);
            }
            catch (Exception exception)
            {
                autoRunning = false;
                cycleStateLabel.Text = "往返发送失败：" + exception.Message;
            }
        }

        private void Pid90Button_Click(object sender, EventArgs e) { StartPidPlan(90); }
        private void Pid180Button_Click(object sender, EventArgs e) { StartPidPlan(180); }
        private void Pid360Button_Click(object sender, EventArgs e) { StartPidPlan(360); }
        private void Pid720Button_Click(object sender, EventArgs e) { StartPidPlan(720); }

        private void SetPidTargetButtonsEnabled(bool enabled)
        {
            pid90Button.Enabled = enabled;
            pid180Button.Enabled = enabled;
            pid360Button.Enabled = enabled;
            pid720Button.Enabled = enabled;
            zeroAnglesButton.Enabled = enabled;
        }

        private void StartPidPlan(int targetAngle)
        {
            if (!client.IsConnected) return;
            if (pidRunning) return;
            bool gyro, motor, statusValid, tempValid;
            double gyroDeg, motorDeg, tempC;
            long gyroTick, motorSeq;
            int motorRawValue, gyroRate;
            byte status;
            short torque;
            string ack;
            double gyroFilteredDeg;
            Snapshot(out gyro, out gyroDeg, out gyroFilteredDeg, out gyroTick, out motor, out motorRawValue,
                out motorDeg, out motorSeq, out statusValid, out status, out tempValid,
                out tempC, out torque, out ack, out gyroRate);
            if (!motor)
            {
                MessageBox.Show(this, "尚未收到电机位置回复 0x0409，无法直接定位。",
                    "直接定位", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            try
            {
                if (!angleZeroValid)
                {
                    gyroZeroDeg = gyro ? gyroDeg : 0.0;
                    motorZeroRaw = motorRawValue;
                    motorZeroEstimatedDeg = motorDeg;
                    angleZeroValid = true;
                }
                autoRunning = false;
                ReleaseGyroDisplayHold(1000);
                EnsureMotorLocked();
                SendMotionSettings();

                directTargetAngle = targetAngle;
                directTargetRaw = motorZeroRaw + AngleToCommandCounts(
                    targetAngle, (double)speedInput.Value);
                pidLastCommandRaw = directTargetRaw;
                pidEncoderSettledUtc = DateTime.MinValue;
                pidPhaseStartedUtc = DateTime.UtcNow;
                cycleSentCount = 0;
                pidRunning = true;
                SetPidTargetButtonsEnabled(false);
                pidStopButton.Enabled = true;
                startCycleButton.Enabled = false;
                stopCycleButton.Enabled = false;
                client.Send(CanProtocol.AbsoluteTarget(directTargetRaw));
                cycleStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                    "直接定位中 · 目标 +{0}°（相对清零位置）\r\n目标编码器计数={1}，仅使用电机内部编码器闭环。",
                    targetAngle, directTargetRaw);
                commandStateLabel.Text =
                    "已发送直接目标 +" + targetAngle + "°，不进行陀螺仪PID修正。\r\n陀螺仪实时显示实际跟随角度。";
            }
            catch (Exception exception)
            {
                pidRunning = false;
                SetPidTargetButtonsEnabled(true);
                cycleStateLabel.Text = "直接定位启动失败：" + exception.Message;
            }
        }

        private void PidStopButton_Click(object sender, EventArgs e)
        {
            if (!pidRunning) return;
            StopPidInternal("用户停止直接定位");
        }

        private void StopPidInternal(string reason)
        {
            if (!pidRunning) return;
            pidRunning = false;
            pidClosingLoop = false;
            pidTrim.Reset();
            SetPidTargetButtonsEnabled(client.IsConnected);
            pidStopButton.Enabled = false;
            startCycleButton.Enabled = client.IsConnected;
            cycleStateLabel.Text = reason + "。不再发送新的修正目标；\r\n最后一条已发目标仍由电机继续执行。";
            commandStateLabel.Text = "直接定位已停止。陀螺仪继续实时显示实际角度。";
        }

        private int PidCommandRaw(double baseDegrees, double trimDegrees)
        {
            double counts = (baseDegrees + trimDegrees) * NominalCountsPerDegree;
            int rounded = (int)Math.Round(counts, MidpointRounding.AwayFromZero);
            return pidMotorOriginRaw + pidDirection * rounded;
        }

        private void BeginPidPhase(bool returning)
        {
            pidReturning = returning;
            pidClosingLoop = false;
            pidStableCount = 0;
            pidTrim.Reset();
            int target = pidPlan[pidTargetIndex];
            pidBaseDesiredDegrees = returning ? 0.0 : (double)target;
            pidSetpoint = pidGyroOrigin + pidBaseDesiredDegrees;
            pidTrueSetpoint = pidGyroTrueOrigin + pidBaseDesiredDegrees;
            pidLastCommandRaw = PidCommandRaw(pidBaseDesiredDegrees, 0.0);
            client.Send(CanProtocol.AbsoluteTarget(pidLastCommandRaw));
            pidPhaseStartedUtc = DateTime.UtcNow;
            pidEncoderSettledUtc = DateTime.MinValue;
            pidLastUpdateUtc = DateTime.MinValue;
            cycleStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                "PID运行 · {0}° {1} → {2:0.###}°\r\nKp=0.70 Ki=0.25 Kd=0，周期1s，修正±30°，积分±120°·s。等待内环接近目标。",
                target, returning ? "返回" : "正转", pidBaseDesiredDegrees);
            commandStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                "PID外环 · 目标 {0:0.###}° · 陀螺仪当前 {1:0.000}° · 等待编码器预定位",
                pidSetpoint - pidGyroOrigin, 0.0);
        }

        private void ProcessPid(DateTime now)
        {
            bool gyro, motor, statusValid, tempValid;
            double gyroDeg, motorDeg, tempC, gyroFilteredDeg;
            long gyroTick, motorSeq;
            int motorRawValue, gyroRate;
            byte status;
            short torque;
            string ack;
            Snapshot(out gyro, out gyroDeg, out gyroFilteredDeg, out gyroTick, out motor, out motorRawValue,
                out motorDeg, out motorSeq, out statusValid, out status, out tempValid,
                out tempC, out torque, out ack, out gyroRate);
            if (!motor)
            {
                FailPid("电机位置反馈中断，直接定位已停止。");
                return;
            }
            if ((now - pidPhaseStartedUtc).TotalSeconds > DirectTimeoutSeconds)
            {
                FailPid("直接定位超时：30秒内编码器未到达目标。");
                return;
            }

            int remainingCounts = directTargetRaw - motorRawValue;
            if (Math.Abs(remainingCounts) <= DirectToleranceCounts)
            {
                if (pidEncoderSettledUtc == DateTime.MinValue)
                    pidEncoderSettledUtc = now;
                if ((now - pidEncoderSettledUtc).TotalSeconds >= DirectSettleSeconds)
                {
                    int encoderDelta = motorRawValue - motorZeroRaw;
                    if (gyro && SecondsSince(gyroTick) < 0.6 &&
                        Math.Abs(encoderDelta) > 100 &&
                        calibratedMotorDisplayCountsPerTurn > 1.0)
                    {
                        double encoderDegrees = -(double)encoderDelta * 360.0 /
                            calibratedMotorDisplayCountsPerTurn;
                        double rawGyroRelative = gyroDeg - gyroZeroDeg;
                        if (Math.Abs(encoderDegrees) > 10.0 &&
                            Math.Abs(rawGyroRelative) > 10.0 &&
                            Math.Sign(encoderDegrees) == Math.Sign(rawGyroRelative))
                        {
                            double activeScale = rawGyroRelative > 0.0
                                ? gyroPositiveTrackingScale : gyroNegativeTrackingScale;
                            double currentDisplay = rawGyroRelative * activeScale;
                            double error = encoderDegrees - currentDisplay;
                            if (Math.Abs(error) > GyroTrackingAllowedErrorDegrees)
                            {
                                double desiredDisplay = encoderDegrees -
                                    Math.Sign(error) * GyroTrackingTargetErrorDegrees;
                                double scale = desiredDisplay / rawGyroRelative;
                                if (scale >= 0.75 && scale <= 1.35)
                                {
                                    if (rawGyroRelative > 0.0)
                                        gyroPositiveTrackingScale = scale;
                                    else
                                        gyroNegativeTrackingScale = scale;
                                }
                            }
                        }
                    }
                    pidRunning = false;
                    pidClosingLoop = false;
                    SetPidTargetButtonsEnabled(client.IsConnected);
                    pidStopButton.Enabled = false;
                    startCycleButton.Enabled = client.IsConnected;
                    stopCycleButton.Enabled = client.IsConnected;
                    // Keep showing the live gyro angle after encoder arrival.
                    // The normal quiet window (with multi-sample averaging)
                    // decides later whether the shaft is truly stationary.
                    ReleaseGyroDisplayHold(0);
                    cycleStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                        "定位完成 · 目标 +{0}° · 编码器当前={1}。",
                        directTargetAngle, motorRawValue);
                    commandStateLabel.Text =
                        "电机已到编码器目标；青色为陀螺仪实时实际角度。\r\n可直接点击清零，或发送新的目标角度。";
                    return;
                }
            }
            else
            {
                pidEncoderSettledUtc = DateTime.MinValue;
            }

            string gyroText = gyro && SecondsSince(gyroTick) < 0.6
                ? (gyroDeg - gyroZeroDeg).ToString("+0.00;-0.00;0.00", CultureInfo.InvariantCulture) + "°"
                : "--";
            commandStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                "直接定位 · 目标 +{0}° · 编码器剩余 {1} 计数\r\n陀螺仪实时 {2} · 不修正电机目标",
                directTargetAngle, remainingCounts, gyroText);
        }

        private void ProcessPidLegacy(DateTime now)
        {
            bool gyro, motor, statusValid, tempValid;
            double gyroDeg, motorDeg, tempC;
            long gyroTick, motorSeq;
            int motorRawValue, gyroRate;
            byte status;
            short torque;
            string ack;
            double gyroFilteredDeg;
            Snapshot(out gyro, out gyroDeg, out gyroFilteredDeg, out gyroTick, out motor, out motorRawValue,
                out motorDeg, out motorSeq, out statusValid, out status, out tempValid,
                out tempC, out torque, out ack, out gyroRate);
            if (!gyro || SecondsSince(gyroTick) > 0.8)
            {
                FailPid("陀螺仪 0x0120 数据中断，PID外环已停止。");
                return;
            }
            if (!motor)
            {
                FailPid("电机位置反馈中断，PID外环已停止。");
                return;
            }
            if ((now - pidPhaseStartedUtc).TotalSeconds > PidPhaseTimeoutSeconds)
            {
                FailPid(string.Format(CultureInfo.InvariantCulture,
                    "PID阶段超时：目标{0:0.###}°，当前陀螺仪{1:0.000}°，误差{2:+0.000;-0.000}°。",
                    pidSetpoint - pidGyroOrigin, gyroDeg - pidGyroTrueOrigin, pidTrueSetpoint - gyroDeg));
                return;
            }

            if (!pidClosingLoop)
            {
                // Inner motor loop drives feed-forward counts first. Outer PID
                // takes over after the encoder target has stopped moving.
                if (Math.Abs(motorRawValue - pidLastCommandRaw) <= 50)
                {
                    if (pidEncoderSettledUtc == DateTime.MinValue)
                        pidEncoderSettledUtc = now;
                    if ((now - pidEncoderSettledUtc).TotalMilliseconds >= 550)
                    {
                        // First move also detects gyro polarity. If +counts
                        // makes the gyro decrease, reverse the outer mapping.
                        if (!pidReturning && pidTargetIndex == 0 && pidDirection == 1)
                        {
                            double observed = gyroDeg - pidGyroTrueOrigin;
                            double requested = pidBaseDesiredDegrees;
                            if (observed < -Math.Max(5.0, requested * 0.20))
                            {
                                pidDirection = -1;
                                BeginPidPhase(false);
                                cycleStateLabel.Text =
                                    "检测到陀螺仪方向与正计数相反，已自动把PID驱动方向设为 −1。\r\n" +
                                    "正在重新建立正转预定位。";
                                return;
                            }
                        }
                        pidClosingLoop = true;
                        pidTrim.Reset();
                        pidStableCount = 0;
                        pidLastUpdateUtc = now.AddMilliseconds(-PidUpdateMilliseconds);
                        cycleStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                            "PID运行 · {0}° {1} · 内环已到位\r\n开始用陀螺仪误差修正，当前误差 {2:+0.000;-0.000}°。",
                            pidPlan[pidTargetIndex], pidReturning ? "返回" : "正转",
                            pidSetpoint - gyroFilteredDeg);
                    }
                }
                else
                {
                    pidEncoderSettledUtc = DateTime.MinValue;
                }
                return;
            }

            if ((now - pidLastUpdateUtc).TotalMilliseconds < PidUpdateMilliseconds) return;
            double dt = pidLastUpdateUtc == DateTime.MinValue
                ? PidUpdateMilliseconds / 1000.0
                : (now - pidLastUpdateUtc).TotalSeconds;
            pidLastUpdateUtc = now;
            double error = pidSetpoint - gyroFilteredDeg;
            double trueError = pidTrueSetpoint - gyroDeg;
            double trimDegrees = pidTrim.Update(error, dt);
            int correctedRaw = PidCommandRaw(pidBaseDesiredDegrees, trimDegrees);
            if (correctedRaw != pidLastCommandRaw)
            {
                client.Send(CanProtocol.AbsoluteTarget(correctedRaw));
                pidLastCommandRaw = correctedRaw;
            }

            double relativeGyro = gyroDeg - pidGyroTrueOrigin;
            double relativeMotor = motorDeg - pidMotorOriginEstimate;
            commandStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                "PID外环 · 目标 {0:+0.000;-0.000}° · 真实 {1:+0.000;-0.000}° · 滤波误差 {2:+0.000;-0.000}°\r\n真实误差 {3:+0.000;-0.000}° · PID修正 {4:+0.000;-0.000}° · 电机估算 {5:+0.000;-0.000}°",
                pidSetpoint - pidGyroOrigin, relativeGyro, error, trueError, trimDegrees, relativeMotor);

            double tolerance = pidReturning
                ? PidReturnToleranceDegrees
                : PidForwardToleranceDegrees;
            if (Math.Abs(error) <= tolerance && Math.Abs(trueError) <= PidReturnToleranceDegrees)
            {
                pidStableCount++;
            }
            else
            {
                pidStableCount = 0;
            }
            if (pidStableCount >= PidStableUpdatesRequired)
            {
                CompletePidPhase(error, trueError);
            }
        }

        private void CompletePidPhase(double filteredResidualToSetpoint, double trueResidualToSetpoint)
        {
            pidStableCount = 0;
            if (!pidReturning)
            {
                pidForwardResidual = trueResidualToSetpoint;
                BeginPidPhase(true);
                return;
            }

            // Signed true gyroscope error relative to the commanded return zero.
            double gyroNowError = trueResidualToSetpoint;
            pidResults.Add(string.Format(CultureInfo.InvariantCulture,
                "{0}°→0°: 去程误差 {1:+0.000;-0.000}°, 返回误差 {2:+0.000;-0.000}°",
                pidPlan[pidTargetIndex], pidForwardResidual, gyroNowError));
            if (Math.Abs(gyroNowError) >= PidReturnToleranceDegrees)
            {
                FailPid(string.Format(CultureInfo.InvariantCulture,
                    "PID回到零位误差{0:0.000}°，超过0.5°标准。", gyroNowError));
                return;
            }
            pidTargetIndex++;
            if (pidTargetIndex >= pidPlan.Length)
            {
                pidRunning = false;
                pidClosingLoop = false;
                pidTrim.Reset();
                // Legacy PID completion follows the same rule: live display
                // first, then the normal quiet-window averaging.
                ReleaseGyroDisplayHold(0);
                SetPidTargetButtonsEnabled(client.IsConnected);
                pidStopButton.Enabled = false;
                startCycleButton.Enabled = client.IsConnected;
                stopCycleButton.Enabled = client.IsConnected;
                string summary = string.Join(" | ", pidResults.ToArray());
                cycleStateLabel.Text = string.Format(CultureInfo.InvariantCulture,
                    "PID {0}° 测试完成：正转到目标并返回本次起点。\r\n{1}",
                    pidPlan[0], summary);
                commandStateLabel.Text =
                    "返回误差 < 0.5°，最终由PID停在本次测试起点附近。\r\n" +
                    "电机保持锁定；曲线保留相对起点的两路数据。";
                return;
            }
            BeginPidPhase(false);
        }

        private double pidForwardResidual;

        private void FailPid(string message)
        {
            pidRunning = false;
            pidClosingLoop = false;
            pidTrim.Reset();
            SetPidTargetButtonsEnabled(client.IsConnected);
            pidStopButton.Enabled = false;
            startCycleButton.Enabled = client.IsConnected;
            stopCycleButton.Enabled = client.IsConnected;
            cycleStateLabel.Text = message + "\r\n直接定位已停止，最后目标仍可能由电机保持。";
            commandStateLabel.Text = "直接定位停止：" + message;
        }

        private void MainForm_FormClosing(object sender, FormClosingEventArgs e)
        {
            closing = true;
            pollTimer.Stop();
            renderTimer.Stop();
            autoRunning = false;
            pidRunning = false;
            pidTrim.Reset();
            client.Dispose();
        }
    }
}
