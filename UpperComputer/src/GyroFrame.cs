using System;

namespace GyroUpperComputer
{
    /// <summary>
    /// Decoded 0x120 gyroscope payload.
    /// Layout: int32 reported angle (0.001 deg before the bench ×4 calibration),
    /// int16 rate raw, int16 temperature raw.
    /// </summary>
    public sealed class GyroFrame
    {
        public const int CanId = 0x120;
        // Bench calibration: the old firmware/280 path under-reports angular
        // rate and integrated angle by four.  The corrected effective scale is
        // 280 / 4 = 70 raw counts per deg/s.
        public const double CalibrationFactor = 4.0;
        public const double RateCountsPerDps = 280.0 / CalibrationFactor;

        public int AngleMillidegrees { get; private set; }
        public short AngularRateRaw { get; private set; }
        public short TemperatureRaw { get; private set; }

        public double AngleDegrees
        {
            get { return AngleMillidegrees / 1000.0; }
        }

        public double AngularRateDps
        {
            get { return AngularRateRaw / RateCountsPerDps; }
        }

        /// <summary>
        /// Raw firmware angle in the old nominal degrees. Unwrapping must keep
        /// using this value because the firmware still transmits -180..+180
        /// in its uncalibrated units. AngleUnwrapper applies the ×4 factor only
        /// after it has reconstructed continuous turns.
        /// </summary>
        public double ReportedAngleDegrees
        {
            get { return AngleDegrees; }
        }

        public double TemperatureCelsius
        {
            get { return 25.0 + (TemperatureRaw - 400.0) / 16.0; }
        }

        public static bool TryParse(string line, out GyroFrame frame)
        {
            frame = null;

            int id;
            byte[] data;
            if (!SlcanProtocol.TryParseStandardData(line, out id, out data))
            {
                return false;
            }

            if (id != CanId || data.Length != 8)
            {
                return false;
            }

            uint angleBits =
                (uint)data[0] |
                ((uint)data[1] << 8) |
                ((uint)data[2] << 16) |
                ((uint)data[3] << 24);

            GyroFrame decoded = new GyroFrame();
            decoded.AngleMillidegrees = unchecked((int)angleBits);
            decoded.AngularRateRaw = unchecked((short)(
                (int)data[4] | ((int)data[5] << 8)));
            decoded.TemperatureRaw = unchecked((short)(
                (int)data[6] | ((int)data[7] << 8)));

            frame = decoded;
            return true;
        }
    }
}
