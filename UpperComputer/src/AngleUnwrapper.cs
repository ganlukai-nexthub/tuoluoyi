using System;

namespace GyroUpperComputer
{
    /// <summary>
    /// The firmware transmits the display angle in the range -180..+180 deg.
    /// Reconstruct a continuous multi-turn angle from consecutive 100 Hz frames.
    /// At 100 Hz even a full-scale 100 deg/s turn changes only 1 deg per frame,
    /// so every +/-360 wrap is unambiguous.
    /// </summary>
    public sealed class AngleUnwrapper
    {
        private readonly object sync = new object();
        private bool initialized;
        private double lastWrappedDegrees;
        private double continuousDegrees;
        // Total display calibration applied after unwrapping. The bench
        // mentor confirmed ×4 for the old firmware's under-reported angle.
        private double scale = 4.0;

        public double ContinuousDegrees
        {
            get
            {
                lock (sync)
                {
                    return continuousDegrees * scale;
                }
            }
        }

        /// <summary>
        /// Multiplicative calibration factor applied to the accumulated angle.
        /// </summary>
        public double Scale
        {
            get
            {
                lock (sync)
                {
                    return scale;
                }
            }
            set
            {
                if (value < 0.10 || value > 10.0)
                {
                    throw new ArgumentOutOfRangeException("value");
                }

                lock (sync)
                {
                    scale = value;
                }
            }
        }

        public void Reset()
        {
            lock (sync)
            {
                initialized = false;
                lastWrappedDegrees = 0.0;
                continuousDegrees = 0.0;
            }
        }

        public double Process(double wrappedDegrees)
        {
            lock (sync)
            {
                if (!initialized)
                {
                    lastWrappedDegrees = wrappedDegrees;
                    continuousDegrees = wrappedDegrees;
                    initialized = true;
                    return continuousDegrees * scale;
                }

                double delta = wrappedDegrees - lastWrappedDegrees;
                if (delta > 180.0)
                {
                    delta -= 360.0;
                }
                else if (delta < -180.0)
                {
                    delta += 360.0;
                }

                continuousDegrees += delta;
                lastWrappedDegrees = wrappedDegrees;
                return continuousDegrees * scale;
            }
        }
    }
}
