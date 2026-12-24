using System;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Threading;

namespace GyroUpperComputer
{
    /// <summary>
    /// Opens a USB-CAN adapter in SLCAN mode, selects 1 Mbps and streams frames.
    /// </summary>
    public sealed class GyroSerialClient : IDisposable
    {
        private SerialPort port;
        private Thread readerThread;
        private volatile bool running;

        public event Action<GyroFrame> FrameReceived;
        public event Action<string> ConnectionLost;

        public bool IsConnected
        {
            get
            {
                SerialPort current = port;
                return current != null && current.IsOpen;
            }
        }

        public void Connect(string portName, int baudRate)
        {
            if (IsConnected)
            {
                throw new InvalidOperationException("串口已经连接。");
            }

            SerialPort newPort = new SerialPort(
                portName, baudRate, Parity.None, 8, StopBits.One);
            newPort.Handshake = Handshake.None;
            newPort.Encoding = Encoding.ASCII;
            newPort.NewLine = "\r";
            newPort.ReadTimeout = 300;
            newPort.WriteTimeout = 500;
            newPort.DtrEnable = false;
            newPort.RtsEnable = false;

            try
            {
                newPort.Open();

                // Standard SLCAN setup: close, select 1 Mbps, open channel.
                newPort.Write("C\r");
                Thread.Sleep(60);
                newPort.Write("S8\r");
                Thread.Sleep(60);
                newPort.Write("O\r");
                Thread.Sleep(60);

                try
                {
                    newPort.ReadExisting();
                }
                catch
                {
                    // Some adapters do not return a response to every command.
                }
            }
            catch
            {
                try
                {
                    newPort.Close();
                }
                catch
                {
                }
                throw;
            }

            port = newPort;
            running = true;
            readerThread = new Thread(ReadLoop);
            readerThread.IsBackground = true;
            readerThread.Name = "Gyro SLCAN Receiver";
            readerThread.Start();
        }

        public void Disconnect()
        {
            running = false;
            SerialPort current = port;

            if (current != null)
            {
                try
                {
                    if (current.IsOpen)
                    {
                        current.Write("C\r");
                    }
                }
                catch
                {
                }

                try
                {
                    current.Close();
                }
                catch
                {
                }
            }

            Thread thread = readerThread;
            if (thread != null &&
                thread != Thread.CurrentThread &&
                thread.IsAlive)
            {
                thread.Join(600);
            }

            port = null;
            readerThread = null;
        }

        private void ReadLoop()
        {
            while (running)
            {
                SerialPort current = port;
                if (current == null)
                {
                    break;
                }

                try
                {
                    string line = current.ReadLine();
                    GyroFrame frame;
                    if (GyroFrame.TryParse(line, out frame))
                    {
                        Action<GyroFrame> handler = FrameReceived;
                        if (handler != null)
                        {
                            handler(frame);
                        }
                    }
                }
                catch (TimeoutException)
                {
                    // No complete line yet; keep waiting.
                }
                catch (Exception exception)
                {
                    if (running)
                    {
                        running = false;
                        Action<string> handler = ConnectionLost;
                        if (handler != null)
                        {
                            handler(exception.Message);
                        }
                    }
                    break;
                }
            }
        }

        public void Dispose()
        {
            Disconnect();
        }
    }
}
