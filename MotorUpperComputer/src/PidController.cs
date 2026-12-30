using System;

namespace MotorUpperComputer
{
    /// <summary>
    /// Outer-loop PID trim for the gyro feedback path.
    ///
    /// Input:  target gyro angle minus measured true gyro angle, in degrees.
    /// Output: a small trim added to the feed-forward motor target, in degrees
    ///         at the output shaft.  The motor driver keeps its own fast encoder
    ///         position loop; this controller only removes the slow, output-side
    ///         error seen by the gyroscope.
    /// </summary>
    public sealed class PidController
    {
        private readonly double kp;
        private readonly double ki;
        private readonly double kd;
        private readonly double outputLimit;
        private readonly double integralLimit;
        private readonly double freezeBand;
        private readonly double exitBand;
        private double integral;
        private double previousError;
        private bool hasPrevious;
        private bool integralFrozen;

        public PidController(
            double kp, double ki, double kd,
            double outputLimitDegrees, double integralLimitDegreeSeconds,
            double freezeBandDegrees = 0.0, double exitBandDegrees = 0.0)
        {
            this.kp = kp;
            this.ki = ki;
            this.kd = kd;
            outputLimit = Math.Abs(outputLimitDegrees);
            integralLimit = Math.Abs(integralLimitDegreeSeconds);
            freezeBand = Math.Abs(freezeBandDegrees);
            exitBand = Math.Max(freezeBand, Math.Abs(exitBandDegrees));
        }

        public double Integral
        {
            get { return integral; }
        }

        public void Reset()
        {
            integral = 0.0;
            previousError = 0.0;
            hasPrevious = false;
            integralFrozen = false;
        }

        public double Update(double errorDegrees, double dtSeconds)
        {
            if (double.IsNaN(errorDegrees) || double.IsInfinity(errorDegrees))
            {
                return 0.0;
            }
            if (dtSeconds <= 1e-6 || dtSeconds > 5.0)
            {
                dtSeconds = 0.25;
            }

            double derivative = 0.0;
            if (hasPrevious)
            {
                derivative = (errorDegrees - previousError) / dtSeconds;
            }

            double candidateIntegral = integral + errorDegrees * dtSeconds;
            if (candidateIntegral > integralLimit) candidateIntegral = integralLimit;
            if (candidateIntegral < -integralLimit) candidateIntegral = -integralLimit;

            // Hysteretic integral hold. Once filtered error enters the tight
            // band, stop integrating. Resume only after a real drift exceeds
            // the wider exit band. P and D remain active continuously.
            if (freezeBand > 0.0)
            {
                if (integralFrozen)
                {
                    if (Math.Abs(errorDegrees) > exitBand)
                        integralFrozen = false;
                    else
                        candidateIntegral = integral;
                }
                else if (Math.Abs(errorDegrees) <= freezeBand)
                {
                    integralFrozen = true;
                }
                if (integralFrozen) candidateIntegral = integral;
            }

            double raw = kp * errorDegrees + ki * candidateIntegral + kd * derivative;
            // Conditional integration: do not wind up while the trim saturates.
            if (Math.Abs(raw) <= outputLimit && !integralFrozen)
            {
                integral = candidateIntegral;
            }
            raw = kp * errorDegrees + ki * integral + kd * derivative;
            if (raw > outputLimit) raw = outputLimit;
            if (raw < -outputLimit) raw = -outputLimit;

            previousError = errorDegrees;
            hasPrevious = true;
            return raw;
        }
    }
}
