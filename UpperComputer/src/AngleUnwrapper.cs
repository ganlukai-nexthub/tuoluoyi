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
        private bool initialized;
        private double lastWrappedDegrees;
        private double continuousDegrees;

        public double ContinuousDegrees
        {
            get { return continuousDegrees; }
        }

        public void Reset()
        {
            initialized = false;
            lastWrappedDegrees = 0.0;
            continuousDegrees = 0.0;
        }

        public double Process(double wrappedDegrees)
        {
            if (!initialized)
            {
                lastWrappedDegrees = wrappedDegrees;
                continuousDegrees = wrappedDegrees;
                initialized = true;
                return continuousDegrees;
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
            return continuousDegrees;
        }
    }
}
