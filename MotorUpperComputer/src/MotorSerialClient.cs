using System;
using System.IO.Ports;
using System.Text;
using System.Threading;

namespace MotorUpperComputer
{
    /// <summary>
    /// Dedicated SLCAN client for the new motor application. It is compiled
    /// separately from the original gyro upper computer.
    /// </summary>
    public sealed class MotorSerialClient : IDisposable
    {
        private readonly object writeSync = new object();
        private SerialPort port;
        private Thread readerThread;
        private volatile bool running;

        public event Action<CanMessage> FrameReceived;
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

            SerialPort newPort = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One);
            newPort.Handshake = Handshake.None;
            newPort.Encoding = Encoding.ASCII;
            newPort.NewLine = "\r";
            newPort.ReadTimeout = 250;
            newPort.WriteTimeout = 500;
            newPort.DtrEnable = false;
            newPort.RtsEnable = false;
            try
            {
                newPort.Open();
                newPort.Write("C\r");
                Thread.Sleep(60);
                newPort.Write("S8\r");
                Thread.Sleep(60);
                newPort.Write("O\r");
                Thread.Sleep(100);
                try { newPort.ReadExisting(); } catch { }
            }
            catch
            {
                try { newPort.Close(); } catch { }
                throw;
            }

            port = newPort;
            running = true;
            readerThread = new Thread(ReadLoop);
            readerThread.IsBackground = true;
            readerThread.Name = "Motor SLCAN Receiver";
            readerThread.Start();
        }

        public void Disconnect()
        {
            running = false;
            SerialPort current = port;
            if (current != null)
            {
                lock (writeSync)
                {
                    try { if (current.IsOpen) current.Write("C\r"); } catch { }
                }
                try { current.Close(); } catch { }
            }
            Thread thread = readerThread;
            if (thread != null && thread != Thread.CurrentThread && thread.IsAlive)
            {
                thread.Join(600);
            }
            port = null;
            readerThread = null;
        }

        public void Send(CanMessage message)
        {
            SerialPort current = port;
            if (current == null || !current.IsOpen)
            {
                throw new InvalidOperationException("CAN 串口尚未连接。");
            }
            string text = CanProtocol.EncodeSlcan(message);
            lock (writeSync)
            {
                current.Write(text);
            }
        }

        private void ReadLoop()
        {
            while (running)
            {
                SerialPort current = port;
                if (current == null) break;
                try
                {
                    string line = current.ReadLine();
                    CanMessage message;
                    if (CanProtocol.TryParseSlcan(line, out message))
                    {
                        Action<CanMessage> handler = FrameReceived;
                        if (handler != null) handler(message);
                    }
                }
                catch (TimeoutException)
                {
                }
                catch (Exception exception)
                {
                    if (running)
                    {
                        running = false;
                        Action<string> handler = ConnectionLost;
                        if (handler != null) handler(exception.Message);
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
