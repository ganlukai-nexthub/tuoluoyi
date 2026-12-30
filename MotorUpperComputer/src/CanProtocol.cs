using System;
using System.Globalization;
using System.Text;

namespace MotorUpperComputer
{
    public sealed class CanMessage
    {
        public int Id { get; private set; }
        public byte[] Data { get; private set; }

        public CanMessage(int id, byte[] data)
        {
            Id = id;
            Data = data ?? new byte[0];
        }
    }

    /// <summary>
    /// Independent protocol implementation for the new motor upper computer.
    /// It does not share source files or assemblies with GyroUpperComputer.
    /// </summary>
    public static class CanProtocol
    {
        public const int DeviceId = 1;
        // Re-benchmarked with the shaft gyroscope on 2026-12-28. At speed 500,
        // two 2339-count moves produced about 355 deg each, so one output turn
        // is about 2368 counts. Positive raw counts decrease gyro angle.
        public const double EncoderCountsPerOutputTurn = 2368.0;
        public const int Rotate360TargetRaw = 2368;
        // Bench calibration for the existing GyroSPI firmware: its integrated
        // angle and angular-rate readings under-report by four.
        // 24-bit firmware now integrates with effective scale 71680/4=17920.
        // Its reported angle is already in physical degrees; the old ×4
        // bench compensation for the 16-bit firmware must not be applied.
        public const double GyroCalibrationFactor = 1.0;

        public static CanMessage PositionQuery()
        {
            return new CanMessage(0x0408, new byte[] { 0x01, 0x08 });
        }

        public static CanMessage StatusQuery()
        {
            return new CanMessage(0x0408, new byte[] { 0x01, 0x25 });
        }

        public static CanMessage TemperatureQuery()
        {
            return new CanMessage(0x0408, new byte[] { 0x01, 0x06 });
        }

        public static CanMessage SpeedSetting(uint raw)
        {
            return new CanMessage(0x0415, new byte[] {
                (byte)raw, (byte)(raw >> 8), (byte)(raw >> 16),
                (byte)(raw >> 24), 0x01 });
        }

        public static CanMessage AccelerationSetting(uint raw)
        {
            return new CanMessage(0x0414, new byte[] {
                (byte)raw, (byte)(raw >> 8), (byte)(raw >> 16),
                (byte)(raw >> 24), 0x01 });
        }

        public static CanMessage RelativeTarget(int raw)
        {
            uint value = unchecked((uint)raw);
            return new CanMessage(0x0416, new byte[] {
                (byte)value, (byte)(value >> 8), (byte)(value >> 16),
                (byte)(value >> 24), 0x01, 0x00 });
        }

        public static CanMessage AbsoluteTarget(int raw)
        {
            uint value = unchecked((uint)raw);
            return new CanMessage(0x0416, new byte[] {
                (byte)value, (byte)(value >> 8), (byte)(value >> 16),
                (byte)(value >> 24), 0x01, 0x05 });
        }

        public static CanMessage LockSetting(bool enabled)
        {
            return new CanMessage(0x0413, new byte[] {
                enabled ? (byte)0x5A : (byte)0x4A, 0x00, 0x00, 0x00, 0x01 });
        }

        public static bool TryParseSlcan(string line, out CanMessage message)
        {
            message = null;
            if (line == null)
            {
                return false;
            }
            string text = line.Trim('\r', '\n', ' ', '\t', '\0', '\a');
            if (text.Length < 5 || text[0] != 't')
            {
                return false;
            }
            int id;
            if (!int.TryParse(text.Substring(1, 3), NumberStyles.HexNumber,
                CultureInfo.InvariantCulture, out id))
            {
                return false;
            }
            int length;
            if (!TryHex(text[4], out length) || length < 0 || length > 8 ||
                text.Length != 5 + length * 2)
            {
                return false;
            }
            byte[] data = new byte[length];
            for (int i = 0; i < length; i++)
            {
                int high;
                int low;
                if (!TryHex(text[5 + i * 2], out high) ||
                    !TryHex(text[6 + i * 2], out low))
                {
                    return false;
                }
                data[i] = (byte)((high << 4) | low);
            }
            message = new CanMessage(id, data);
            return true;
        }

        public static string EncodeSlcan(CanMessage message)
        {
            StringBuilder builder = new StringBuilder();
            builder.Append('t');
            builder.Append(message.Id.ToString("X3", CultureInfo.InvariantCulture));
            builder.Append(message.Data.Length.ToString("X1", CultureInfo.InvariantCulture));
            foreach (byte value in message.Data)
            {
                builder.Append(value.ToString("X2", CultureInfo.InvariantCulture));
            }
            builder.Append('\r');
            return builder.ToString();
        }

        public static int ReadInt32(byte[] data, int offset)
        {
            uint value = (uint)data[offset] |
                ((uint)data[offset + 1] << 8) |
                ((uint)data[offset + 2] << 16) |
                ((uint)data[offset + 3] << 24);
            return unchecked((int)value);
        }

        public static short ReadInt16(byte[] data, int offset)
        {
            return unchecked((short)((int)data[offset] | ((int)data[offset + 1] << 8)));
        }

        public static double EncoderCountsToEstimatedDegrees(int raw)
        {
            // Positive motor raw counts rotate opposite to positive gyro angle.
            return -raw * 360.0 / EncoderCountsPerOutputTurn;
        }

        private static bool TryHex(char value, out int result)
        {
            if (value >= '0' && value <= '9')
            {
                result = value - '0';
                return true;
            }
            if (value >= 'a' && value <= 'f')
            {
                result = value - 'a' + 10;
                return true;
            }
            if (value >= 'A' && value <= 'F')
            {
                result = value - 'A' + 10;
                return true;
            }
            result = 0;
            return false;
        }
    }
}
