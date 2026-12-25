using System;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Threading;
using System.Windows.Forms;

namespace GyroUpperComputer
{
    public sealed class MainForm : Form
    {
        private static readonly Color BackgroundColor = Color.FromArgb(12, 18, 28);
        private static readonly Color CardColor = Color.FromArgb(22, 32, 47);
        private static readonly Color CardBorderColor = Color.FromArgb(39, 55, 76);
        private static readonly Color TextColor = Color.FromArgb(238, 244, 250);
        private static readonly Color MutedColor = Color.FromArgb(142, 160, 180);
        private static readonly Color AccentColor = Color.FromArgb(55, 211, 184);
        private static readonly Color WarningColor = Color.FromArgb(255, 184, 77);
        private static readonly Color ErrorColor = Color.FromArgb(255, 104, 112);

        private readonly GyroSerialClient client = new GyroSerialClient();
        private readonly RateStabilizer stabilizer = new RateStabilizer(0.25);
        private readonly AngleUnwrapper angleUnwrapper = new AngleUnwrapper();
        private readonly Stopwatch uiThrottle = Stopwatch.StartNew();

        private ComboBox portCombo;
        private ComboBox baudCombo;
        private Button refreshButton;
        private Button connectButton;
        private Button resetFilterButton;
        private NumericUpDown deadbandInput;
        private NumericUpDown angleScaleInput;
        private Label statusLabel;
        private Label rateValueLabel;
        private Label rateStateLabel;
        private Label rawRateLabel;
        private Label angleValueLabel;
        private Label temperatureValueLabel;
        private Label frameCountLabel;
        private Label hintLabel;

        private int frameCount;
        private volatile bool closing;

        public MainForm()
        {
            Text = "陀螺仪上位机 - XV7001BB";
            ClientSize = new Size(1020, 704);
            MinimumSize = new Size(1036, 743);
            MaximumSize = new Size(1036, 743);
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = BackgroundColor;
            ForeColor = TextColor;
            Font = new Font("Microsoft YaHei UI", 9F, FontStyle.Regular);
            FormBorderStyle = FormBorderStyle.FixedSingle;
            MaximizeBox = false;
            AutoScaleMode = AutoScaleMode.Dpi;

            BuildUi();
            PopulateBaudRates();
            RefreshPorts();

            client.FrameReceived += Client_FrameReceived;
            client.ConnectionLost += Client_ConnectionLost;
            FormClosing += MainForm_FormClosing;
        }

        private void BuildUi()
        {
            Label title = new Label();
            title.Text = "陀螺仪实时监测";
            title.Font = new Font("Microsoft YaHei UI", 22F, FontStyle.Bold);
            title.ForeColor = TextColor;
            title.Location = new Point(30, 20);
            title.Size = new Size(360, 46);
            Controls.Add(title);

            Label subtitle = new Label();
            subtitle.Text = "XV7001BB · CAN 1 Mbps · 100 Hz · 积分角度与角速度 ×4 标定";
            subtitle.ForeColor = MutedColor;
            subtitle.Location = new Point(33, 66);
            subtitle.Size = new Size(420, 22);
            Controls.Add(subtitle);

            statusLabel = new Label();
            statusLabel.Text = "● 未连接";
            statusLabel.ForeColor = MutedColor;
            statusLabel.TextAlign = ContentAlignment.MiddleRight;
            statusLabel.Font = new Font("Microsoft YaHei UI", 10F, FontStyle.Bold);
            statusLabel.Location = new Point(760, 34);
            statusLabel.Size = new Size(228, 28);
            Controls.Add(statusLabel);

            Panel connectionPanel = CreateCard(new Point(28, 100), new Size(964, 74));
            Controls.Add(connectionPanel);

            Label portLabel = CreateCaption("串口", new Point(20, 27), new Size(42, 22));
            connectionPanel.Controls.Add(portLabel);

            portCombo = new ComboBox();
            portCombo.DropDownStyle = ComboBoxStyle.DropDownList;
            portCombo.FlatStyle = FlatStyle.Flat;
            portCombo.Location = new Point(66, 23);
            portCombo.Size = new Size(128, 27);
            connectionPanel.Controls.Add(portCombo);

            refreshButton = CreateButton("刷新", new Point(202, 21), new Size(58, 31), false);
            refreshButton.Click += RefreshButton_Click;
            connectionPanel.Controls.Add(refreshButton);

            Label baudLabel = CreateCaption("波特率", new Point(276, 27), new Size(58, 22));
            connectionPanel.Controls.Add(baudLabel);

            baudCombo = new ComboBox();
            baudCombo.DropDownStyle = ComboBoxStyle.DropDownList;
            baudCombo.FlatStyle = FlatStyle.Flat;
            baudCombo.Location = new Point(338, 23);
            baudCombo.Size = new Size(98, 27);
            connectionPanel.Controls.Add(baudCombo);

            connectButton = CreateButton("连接设备", new Point(452, 19), new Size(122, 35), true);
            connectButton.Click += ConnectButton_Click;
            connectionPanel.Controls.Add(connectButton);

            Label deadbandLabel = CreateCaption(
                "静止死区 (°/s)", new Point(598, 26), new Size(116, 22));
            connectionPanel.Controls.Add(deadbandLabel);

            deadbandInput = new NumericUpDown();
            deadbandInput.DecimalPlaces = 2;
            deadbandInput.Increment = 0.01M;
            deadbandInput.Minimum = 0.00M;
            deadbandInput.Maximum = 1.00M;
            deadbandInput.Value = 0.03M;
            deadbandInput.Location = new Point(718, 23);
            deadbandInput.Size = new Size(70, 27);
            deadbandInput.BackColor = Color.FromArgb(15, 24, 36);
            deadbandInput.ForeColor = TextColor;
            deadbandInput.BorderStyle = BorderStyle.FixedSingle;
            deadbandInput.ValueChanged += DeadbandInput_ValueChanged;
            connectionPanel.Controls.Add(deadbandInput);

            resetFilterButton = CreateButton(
                "重置滤波", new Point(810, 21), new Size(128, 31), false);
            resetFilterButton.Click += ResetFilterButton_Click;
            connectionPanel.Controls.Add(resetFilterButton);

            Panel ratePanel = CreateCard(new Point(28, 190), new Size(964, 236));
            Controls.Add(ratePanel);

            Label rateTitle = CreateCaption(
                "实时角速度", new Point(28, 20), new Size(180, 24));
            rateTitle.Font = new Font("Microsoft YaHei UI", 11F, FontStyle.Bold);
            ratePanel.Controls.Add(rateTitle);

            Label rateNote = new Label();
            rateNote.Text = "平滑滤波 + 零速死区";
            rateNote.ForeColor = MutedColor;
            rateNote.TextAlign = ContentAlignment.MiddleRight;
            rateNote.Location = new Point(720, 20);
            rateNote.Size = new Size(214, 24);
            ratePanel.Controls.Add(rateNote);

            rateValueLabel = new Label();
            rateValueLabel.Text = "0.00";
            rateValueLabel.Font = new Font("Segoe UI", 68F, FontStyle.Bold);
            rateValueLabel.ForeColor = AccentColor;
            rateValueLabel.TextAlign = ContentAlignment.MiddleLeft;
            rateValueLabel.Location = new Point(26, 52);
            rateValueLabel.Size = new Size(400, 126);
            ratePanel.Controls.Add(rateValueLabel);

            Label unitLabel = new Label();
            unitLabel.Text = "°/s";
            unitLabel.Font = new Font("Microsoft YaHei UI", 23F, FontStyle.Bold);
            unitLabel.ForeColor = TextColor;
            unitLabel.Location = new Point(418, 96);
            unitLabel.Size = new Size(110, 50);
            ratePanel.Controls.Add(unitLabel);

            rawRateLabel = new Label();
            rawRateLabel.Text = "设备原始角速度：--";
            rawRateLabel.ForeColor = MutedColor;
            rawRateLabel.Location = new Point(30, 190);
            rawRateLabel.Size = new Size(460, 24);
            ratePanel.Controls.Add(rawRateLabel);

            rateStateLabel = new Label();
            rateStateLabel.Text = "等待数据";
            rateStateLabel.Font = new Font("Microsoft YaHei UI", 12F, FontStyle.Bold);
            rateStateLabel.ForeColor = WarningColor;
            rateStateLabel.BackColor = Color.FromArgb(28, 42, 58);
            rateStateLabel.TextAlign = ContentAlignment.MiddleCenter;
            rateStateLabel.Location = new Point(720, 78);
            rateStateLabel.Size = new Size(214, 44);
            ratePanel.Controls.Add(rateStateLabel);

            Label stableNote = new Label();
            stableNote.Text = "静止时显示值锁定为 0.00 °/s";
            stableNote.ForeColor = MutedColor;
            stableNote.TextAlign = ContentAlignment.MiddleRight;
            stableNote.Location = new Point(642, 135);
            stableNote.Size = new Size(292, 24);
            ratePanel.Controls.Add(stableNote);

            Panel anglePanel = CreateCard(new Point(28, 444), new Size(312, 144));
            Controls.Add(anglePanel);
            AddMetric(anglePanel, "累计角度", "0.000°", out angleValueLabel);
            angleValueLabel.Location = new Point(24, 49);
            angleValueLabel.Size = new Size(264, 58);

            Label scaleLabel = CreateCaption(
                "比例系数", new Point(130, 113), new Size(66, 22));
            anglePanel.Controls.Add(scaleLabel);

            angleScaleInput = new NumericUpDown();
            angleScaleInput.DecimalPlaces = 2;
            angleScaleInput.Increment = 0.01M;
            angleScaleInput.Minimum = 0.10M;
            angleScaleInput.Maximum = 10.00M;
            // Total multiplier, not an extra multiplier on top of ×4.
            angleScaleInput.Value = 4.00M;
            angleScaleInput.Location = new Point(200, 109);
            angleScaleInput.Size = new Size(72, 27);
            angleScaleInput.BackColor = Color.FromArgb(15, 24, 36);
            angleScaleInput.ForeColor = TextColor;
            angleScaleInput.BorderStyle = BorderStyle.FixedSingle;
            angleScaleInput.ValueChanged += AngleScaleInput_ValueChanged;
            anglePanel.Controls.Add(angleScaleInput);

            Panel temperaturePanel = CreateCard(new Point(354, 444), new Size(312, 144));
            Controls.Add(temperaturePanel);
            AddMetric(temperaturePanel, "温度", "--.-- ℃", out temperatureValueLabel);

            Panel countPanel = CreateCard(new Point(680, 444), new Size(312, 144));
            Controls.Add(countPanel);
            AddMetric(countPanel, "已接收 CAN 帧", "0 帧", out frameCountLabel);

            hintLabel = new Label();
            hintLabel.Text =
                "使用前请先在立镖 USB-CAN 助手中点击“断开”，释放 COM 串口。\r\n" +
                "程序按 SLCAN 协议自动设置 1 Mbps，并解析 ID 0x120、DLC 8 的陀螺仪数据帧。";
            hintLabel.ForeColor = MutedColor;
            hintLabel.Location = new Point(30, 614);
            hintLabel.Size = new Size(960, 54);
            Controls.Add(hintLabel);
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
                    e.Graphics.DrawRectangle(
                        pen, 0, 0, panel.Width - 1, panel.Height - 1);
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

        private static void AddMetric(
            Panel parent, string title, string initialValue, out Label valueLabel)
        {
            Label caption = CreateCaption(title, new Point(24, 18), new Size(260, 24));
            parent.Controls.Add(caption);

            Label value = new Label();
            value.Text = initialValue;
            value.ForeColor = TextColor;
            value.Font = new Font("Segoe UI", 25F, FontStyle.Bold);
            value.Location = new Point(24, 56);
            value.Size = new Size(264, 58);
            parent.Controls.Add(value);
            valueLabel = value;
        }

        private void PopulateBaudRates()
        {
            int[] rates = new int[]
            {
                9600, 19200, 38400, 57600, 115200,
                230400, 460800, 921600, 2000000
            };

            foreach (int rate in rates)
            {
                baudCombo.Items.Add(rate);
            }
            // Matches the verified vendor USBtoCAN setting (serial 2000000).
            baudCombo.SelectedItem = 2000000;
        }

        private void RefreshPorts()
        {
            string previous = portCombo.SelectedItem as string;
            string[] ports;
            try
            {
                ports = SerialPort.GetPortNames();
            }
            catch
            {
                ports = new string[0];
            }

            Array.Sort(ports, StringComparer.OrdinalIgnoreCase);
            portCombo.Items.Clear();

            if (ports.Length == 0)
            {
                portCombo.Items.Add("未找到串口");
                portCombo.SelectedIndex = 0;
                connectButton.Enabled = false;
            }
            else
            {
                foreach (string portName in ports)
                {
                    portCombo.Items.Add(portName);
                }

                int previousIndex = previous == null ? -1 : portCombo.Items.IndexOf(previous);
                portCombo.SelectedIndex = previousIndex >= 0 ? previousIndex : 0;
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
            if (portName == null || portName == "未找到串口")
            {
                MessageBox.Show(
                    this, "没有可用的串口，请插入 USB-CAN 后点击刷新。",
                    "陀螺仪上位机", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }

            if (baudCombo.SelectedItem == null)
            {
                return;
            }

            int baudRate = (int)baudCombo.SelectedItem;
            try
            {
                SetStatus("● 正在连接...", WarningColor);
                Application.DoEvents();
                client.Connect(portName, baudRate);

                stabilizer.Reset();
                angleUnwrapper.Reset();
                Interlocked.Exchange(ref frameCount, 0);
                uiThrottle.Restart();
                ResetReadings();
                SetConnectedUi(true);
                SetStatus("● 已连接 · 等待数据", WarningColor);
            }
            catch (UnauthorizedAccessException)
            {
                SetConnectedUi(false);
                SetStatus("● 串口被占用", ErrorColor);
                MessageBox.Show(
                    this,
                    "无法打开 " + portName + "，串口可能被其他软件占用。\r\n" +
                    "请先在立镖 USB-CAN 助手中点击“断开”，再点击连接。",
                    "串口被占用",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Warning);
            }
            catch (Exception exception)
            {
                SetConnectedUi(false);
                SetStatus("● 连接失败", ErrorColor);
                MessageBox.Show(
                    this,
                    "连接 " + portName + " 失败：\r\n" + exception.Message +
                    "\r\n\r\n请确认串口号、USB-CAN 驱动和波特率。",
                    "连接失败",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Error);
            }
        }

        private void DisconnectFromUi()
        {
            client.Disconnect();
            SetConnectedUi(false);
            SetStatus("● 未连接", MutedColor);
            ResetReadings();
        }

        private void SetConnectedUi(bool connected)
        {
            portCombo.Enabled = !connected;
            baudCombo.Enabled = !connected;
            refreshButton.Enabled = !connected;
            connectButton.Text = connected ? "断开连接" : "连接设备";
            connectButton.BackColor = connected
                ? Color.FromArgb(70, 89, 110)
                : AccentColor;
        }

        private void ResetReadings()
        {
            stabilizer.Reset();
            angleUnwrapper.Reset();
            rateValueLabel.Text = "0.00";
            rateStateLabel.Text = "等待数据";
            rateStateLabel.ForeColor = WarningColor;
            rawRateLabel.Text = "设备原始角速度：--";
            angleValueLabel.Text = "0.000°";
            temperatureValueLabel.Text = "--.-- ℃";
            frameCountLabel.Text = "0 帧";
        }

        private void DeadbandInput_ValueChanged(object sender, EventArgs e)
        {
            stabilizer.Deadband = (double)deadbandInput.Value;
        }

        private void AngleScaleInput_ValueChanged(object sender, EventArgs e)
        {
            angleUnwrapper.Scale = (double)angleScaleInput.Value;
        }

        private void ResetFilterButton_Click(object sender, EventArgs e)
        {
            stabilizer.Reset();
            if (client.IsConnected)
            {
                rateValueLabel.Text = "0.00";
                rawRateLabel.Text = "设备原始角速度：--";
            }
        }

        private void Client_FrameReceived(GyroFrame frame)
        {
            double displayedRate = stabilizer.Process(frame.AngularRateDps);
            // Unwrap the firmware's reported -180..+180 angle first, then the
            // unwrapper's default scale 4 converts accumulated angle to truth.
            double continuousAngle = angleUnwrapper.Process(frame.ReportedAngleDegrees);
            int count = Interlocked.Increment(ref frameCount);

            if (uiThrottle.ElapsedMilliseconds < 25)
            {
                return;
            }
            uiThrottle.Restart();

            if (closing || IsDisposed || !IsHandleCreated)
            {
                return;
            }

            try
            {
                BeginInvoke((MethodInvoker)delegate
                {
                    ApplyFrame(frame, displayedRate, continuousAngle, count);
                });
            }
            catch (InvalidOperationException)
            {
            }
        }

        private void ApplyFrame(
            GyroFrame frame, double displayedRate,
            double continuousAngle, int count)
        {
            if (closing || IsDisposed)
            {
                return;
            }

            double roundedRate = RateStabilizer.RoundForDisplay(displayedRate);
            rateValueLabel.Text = roundedRate.ToString("0.00", CultureInfo.InvariantCulture);

            // Corrected scale is 70 raw/(deg/s): 6900 raw is about 98.6 deg/s.
            if (Math.Abs((int)frame.AngularRateRaw) >= 6900)
            {
                rateStateLabel.Text = "接近量程 · 请放慢转动";
                rateStateLabel.ForeColor = ErrorColor;
            }
            else if (roundedRate == 0.0)
            {
                rateStateLabel.Text = "静止 · 零速锁定";
                rateStateLabel.ForeColor = AccentColor;
            }
            else
            {
                rateStateLabel.Text = displayedRate > 0.0 ? "检测到正向转动" : "检测到反向转动";
                rateStateLabel.ForeColor = WarningColor;
            }

            rawRateLabel.Text = string.Format(
                CultureInfo.InvariantCulture,
                "设备原始角速度：{0} / 70 = {1:0.000} °/s（已按×4修正）",
                frame.AngularRateRaw,
                frame.AngularRateDps);

            angleValueLabel.Text = continuousAngle.ToString(
                "0.000", CultureInfo.InvariantCulture) + "°";
            temperatureValueLabel.Text = frame.TemperatureCelsius.ToString(
                "0.00", CultureInfo.InvariantCulture) + " ℃";
            frameCountLabel.Text = count.ToString("N0", CultureInfo.InvariantCulture) + " 帧";

            SetStatus("● 已连接 · 数据正常", AccentColor);
        }

        private void Client_ConnectionLost(string message)
        {
            if (closing || IsDisposed || !IsHandleCreated)
            {
                return;
            }

            try
            {
                BeginInvoke((MethodInvoker)delegate
                {
                    if (closing || IsDisposed)
                    {
                        return;
                    }

                    client.Disconnect();
                    SetConnectedUi(false);
                    SetStatus("● 连接已断开", ErrorColor);
                    hintLabel.Text = "接收已中断：" + message;
                });
            }
            catch (InvalidOperationException)
            {
            }
        }

        private void SetStatus(string text, Color color)
        {
            statusLabel.Text = text;
            statusLabel.ForeColor = color;
        }

        private void MainForm_FormClosing(object sender, FormClosingEventArgs e)
        {
            closing = true;
            client.Dispose();
        }
    }
}
