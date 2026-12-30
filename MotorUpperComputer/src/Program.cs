using System;
using System.IO;
using System.Text;
using System.Threading;
using System.Windows.Forms;

namespace MotorUpperComputer
{
    internal static class Program
    {
        [STAThread]
        private static void Main()
        {
            Application.SetUnhandledExceptionMode(UnhandledExceptionMode.CatchException);
            Application.ThreadException += delegate(object sender, ThreadExceptionEventArgs e)
            {
                WriteCrashLog("UI线程异常", e.Exception);
                MessageBox.Show(
                    "程序遇到错误：\r\n" + e.Exception.Message +
                    "\r\n\r\n错误已写入 MotorUpperComputer_crash.log",
                    "电机上位机", MessageBoxButtons.OK, MessageBoxIcon.Error);
            };
            AppDomain.CurrentDomain.UnhandledException += delegate(object sender, UnhandledExceptionEventArgs e)
            {
                WriteCrashLog("未处理异常", e.ExceptionObject as Exception);
            };

            try
            {
                Application.EnableVisualStyles();
                Application.SetCompatibleTextRenderingDefault(false);
                Application.Run(new MainForm());
            }
            catch (Exception exception)
            {
                WriteCrashLog("启动异常", exception);
                MessageBox.Show(
                    "上位机启动失败：\r\n" + exception.Message +
                    "\r\n\r\n错误已写入 MotorUpperComputer_crash.log",
                    "电机上位机", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private static void WriteCrashLog(string category, Exception exception)
        {
            try
            {
                string path = Path.Combine(
                    AppDomain.CurrentDomain.BaseDirectory, "MotorUpperComputer_crash.log");
                StringBuilder text = new StringBuilder();
                text.AppendLine(DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss.fff"));
                text.AppendLine(category);
                text.AppendLine(exception == null ? "无异常对象" : exception.ToString());
                text.AppendLine(new string('-', 72));
                File.AppendAllText(path, text.ToString(), Encoding.UTF8);
            }
            catch
            {
                // Logging must never replace the original failure.
            }
        }
    }
}
