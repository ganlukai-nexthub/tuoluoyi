using System;

namespace GyroUpperComputer
{
    /// <summary>
    /// Smooths angular-rate readings for display and forces zero-rate noise
    /// inside a configurable deadband to exactly zero.
    /// </summary>
    public sealed class RateStabilizer
    {
        private readonly object sync = new object();
        private readonly double alpha;
        private double deadband = 0.03;
        private double smoothed;
        private bool initialized;

        public RateStabilizer(double smoothingAlpha)
        {
            if (smoothingAlpha <= 0.0 || smoothingAlpha > 1.0)
            {
                throw new ArgumentOutOfRangeException("smoothingAlpha");
            }

            alpha = smoothingAlpha;
        }

        public double Deadband
        {
            get
            {
                lock (sync)
                {
                    return deadband;
                }
            }
            set
            {
                if (value < 0.0)
                {
                    throw new ArgumentOutOfRangeException("value");
                }

                lock (sync)
                {
                    deadband = value;
                    smoothed = 0.0;
                    initialized = false;
                }
            }
        }

        public double SmoothingAlpha
        {
            get { return alpha; }
        }

        public void Reset()
        {
            lock (sync)
            {
                smoothed = 0.0;
                initialized = false;
            }
        }

        public double Process(double rawRateDps)
        {
            lock (sync)
            {
                // At rest the calibrated sensor output is only a few raw counts.
                // Snap the whole reading to zero so the two-decimal display is stable.
                if (Math.Abs(rawRateDps) <= deadband)
                {
                    smoothed = 0.0;
                    initialized = true;
                    return 0.0;
                }

                if (!initialized)
                {
                    smoothed = rawRateDps;
                    initialized = true;
                }
                else
                {
                    smoothed = alpha * rawRateDps + (1.0 - alpha) * smoothed;
                }

                return smoothed;
            }
        }

        public static double RoundForDisplay(double rateDps)
        {
            double rounded = Math.Round(
                rateDps, 2, MidpointRounding.AwayFromZero);

            // Avoid displaying "-0.00".
            if (Math.Abs(rounded) < 0.005)
            {
                return 0.0;
            }

            return rounded;
        }
    }
}
