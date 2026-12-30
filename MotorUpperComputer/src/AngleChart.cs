using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Windows.Forms;

namespace MotorUpperComputer
{
    /// <summary>
    /// Realtime GDI+ chart with independent motor-estimate and gyro series.
    /// Both curves use the same vertical scale so the outer-loop error is visible.
    /// </summary>
    public sealed class AngleChart : Control
    {
        private sealed class Sample
        {
            public DateTime Time;
            public double Value;
            public int Series; // 1 motor estimate, 2 gyroscope true angle
        }

        private readonly List<Sample> samples = new List<Sample>();
        private readonly Color motorColor = Color.FromArgb(91, 156, 246);
        private readonly Color gyroColor = Color.FromArgb(55, 211, 184);
        private readonly Color textColor = Color.FromArgb(238, 244, 250);
        private readonly Color mutedColor = Color.FromArgb(142, 160, 180);
        private readonly Color gridColor = Color.FromArgb(36, 54, 74);
        private readonly Color plotColor = Color.FromArgb(13, 23, 36);
        private readonly double windowSeconds = 30.0;

        public string SourceText { get; set; }

        public AngleChart()
        {
            DoubleBuffered = true;
            ResizeRedraw = true;
            BackColor = Color.FromArgb(15, 24, 36);
            SourceText = "等待角度数据";
        }

        public void Clear()
        {
            samples.Clear();
            Invalidate();
        }

        public void AddMotorSample(DateTime time, double degrees)
        {
            AddSample(time, degrees, 1);
        }

        public void AddGyroSample(DateTime time, double degrees)
        {
            AddSample(time, degrees, 2);
        }

        private void AddSample(DateTime time, double degrees, int series)
        {
            if (double.IsNaN(degrees) || double.IsInfinity(degrees)) return;
            samples.Add(new Sample { Time = time, Value = degrees, Series = series });
            if (samples.Count > 16000) samples.RemoveRange(0, 4000);
            Invalidate();
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            Rectangle plot = new Rectangle(62, 28, Math.Max(20, Width - 84), Math.Max(20, Height - 64));
            using (SolidBrush plotBrush = new SolidBrush(plotColor))
                g.FillRectangle(plotBrush, plot);
            using (Pen border = new Pen(gridColor, 1F))
            {
                g.DrawRectangle(border, plot.X, plot.Y, plot.Width - 1, plot.Height - 1);
            }

            using (Font small = new Font("Segoe UI", 8F))
            using (SolidBrush mutedBrush = new SolidBrush(mutedColor))
            using (SolidBrush textBrush = new SolidBrush(textColor))
            {
                g.DrawString(SourceText ?? "", small, mutedBrush, new PointF(plot.X + 4, 6));
                DateTime now = DateTime.Now;
                DateTime start = now.AddSeconds(-windowSeconds);
                List<Sample> visible = new List<Sample>();
                double minimum = double.MaxValue;
                double maximum = double.MinValue;
                foreach (Sample sample in samples)
                {
                    if (sample.Time >= start)
                    {
                        visible.Add(sample);
                        if (sample.Value < minimum) minimum = sample.Value;
                        if (sample.Value > maximum) maximum = sample.Value;
                    }
                }

                if (visible.Count == 0)
                {
                    using (StringFormat center = new StringFormat())
                    using (Font emptyFont = new Font("Microsoft YaHei UI", 11F))
                    {
                        center.Alignment = StringAlignment.Center;
                        center.LineAlignment = StringAlignment.Center;
                        g.DrawString("等待实时角度数据…\r\n连接后自动描点", emptyFont,
                            mutedBrush, plot, center);
                    }
                    DrawTimeGrid(g, plot, small, mutedBrush);
                    return;
                }

                double span = maximum - minimum;
                double padding = span < 1e-9 ? Math.Max(1.0, Math.Abs(maximum) * 0.02) : span * 0.12;
                double axisMin = minimum - padding;
                double axisMax = maximum + padding;
                double axisSpan = Math.Max(1e-9, axisMax - axisMin);
                using (Pen grid = new Pen(gridColor, 1F))
                {
                    for (int i = 0; i < 5; i++)
                    {
                        float y = plot.Top + plot.Height * i / 4F;
                        g.DrawLine(grid, plot.Left, y, plot.Right, y);
                        double labelValue = axisMax - axisSpan * i / 4.0;
                        string label = labelValue.ToString(
                            Math.Abs(labelValue) >= 100.0 ? "0" : "0.0",
                            CultureInfo.InvariantCulture) + "°";
                        SizeF size = g.MeasureString(label, small);
                        g.DrawString(label, small, mutedBrush,
                            plot.Left - size.Width - 5, y - size.Height / 2F);
                    }
                }
                DrawTimeGrid(g, plot, small, mutedBrush);
                DrawSeries(g, plot, visible, 1, motorColor, DashStyle.Dash, start, axisMin, axisSpan);
                DrawSeries(g, plot, visible, 2, gyroColor, DashStyle.Solid, start, axisMin, axisSpan);

                // Compact legend inside the plot.
                float legendX = plot.Right - 178;
                float legendY = plot.Top + 8;
                using (Pen motorPen = new Pen(motorColor, 2F))
                using (Pen gyroPen = new Pen(gyroColor, 2.4F))
                {
                    motorPen.DashStyle = DashStyle.Dash;
                    g.DrawLine(motorPen, legendX, legendY + 7, legendX + 22, legendY + 7);
                    g.DrawString("电机估算", small, textBrush, legendX + 26, legendY);
                    g.DrawLine(gyroPen, legendX + 96, legendY + 7, legendX + 118, legendY + 7);
                    g.DrawString("陀螺仪真实", small, textBrush, legendX + 122, legendY);
                }
            }
        }

        private void DrawSeries(
            Graphics g, Rectangle plot, List<Sample> visible, int wantedSeries,
            Color color, DashStyle style, DateTime start, double axisMin, double axisSpan)
        {
            List<PointF> points = new List<PointF>();
            foreach (Sample sample in visible)
            {
                if (sample.Series != wantedSeries) continue;
                double xRatio = (sample.Time - start).TotalSeconds / windowSeconds;
                double yRatio = (sample.Value - axisMin) / axisSpan;
                points.Add(new PointF(
                    (float)(plot.Left + Math.Max(0, Math.Min(1, xRatio)) * plot.Width),
                    (float)(plot.Bottom - Math.Max(0, Math.Min(1, yRatio)) * plot.Height)));
            }
            if (points.Count == 0) return;
            if (points.Count >= 2)
            {
                using (Pen line = new Pen(color, wantedSeries == 2 ? 2.4F : 1.9F))
                {
                    line.DashStyle = style;
                    line.LineJoin = LineJoin.Round;
                    line.StartCap = LineCap.Round;
                    line.EndCap = LineCap.Round;
                    g.DrawLines(line, points.ToArray());
                }
            }
            PointF latest = points[points.Count - 1];
            using (SolidBrush brush = new SolidBrush(color))
            {
                g.FillEllipse(brush, latest.X - 3.5F, latest.Y - 3.5F, 7F, 7F);
            }
        }

        private void DrawTimeGrid(Graphics g, Rectangle plot, Font font, Brush brush)
        {
            using (Pen grid = new Pen(gridColor, 1F))
            {
                for (int i = 0; i <= 6; i++)
                {
                    float x = plot.Left + plot.Width * i / 6F;
                    g.DrawLine(grid, x, plot.Top, x, plot.Bottom);
                    string label = i == 6 ? "现在" : string.Format(
                        CultureInfo.InvariantCulture, "-{0:0}s", windowSeconds * (6 - i) / 6.0);
                    SizeF size = g.MeasureString(label, font);
                    g.DrawString(label, font, brush, x - size.Width / 2F, plot.Bottom + 5);
                }
            }
        }
    }
}
