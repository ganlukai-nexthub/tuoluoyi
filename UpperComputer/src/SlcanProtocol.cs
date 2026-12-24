using System;
using System.Globalization;

namespace GyroUpperComputer
{
    /// <summary>
    /// Parser for the standard Lawicel SLCAN serial text protocol.
    /// Example: t1208D9FFFFFF01007201
    /// </summary>
    public static class SlcanProtocol
    {
        public static bool TryParseStandardData(
            string line, out int id, out byte[] data)
        {
            id = 0;
            data = null;

            if (line == null)
            {
                return false;
            }

            string text = line.Trim('\r', '\n', ' ', '\t', '\0', '\a');
            if (text.Length < 5 || text[0] != 't')
            {
                return false;
            }

            if (!int.TryParse(
                text.Substring(1, 3),
                NumberStyles.HexNumber,
                CultureInfo.InvariantCulture,
                out id))
            {
                return false;
            }

            int length;
            if (!TryHexNibble(text[4], out length) || length > 8)
            {
                return false;
            }

            if (text.Length < 5 + length * 2)
            {
                return false;
            }

            byte[] payload = new byte[length];
            for (int i = 0; i < length; i++)
            {
                int high;
                int low;
                if (!TryHexNibble(text[5 + i * 2], out high) ||
                    !TryHexNibble(text[6 + i * 2], out low))
                {
                    return false;
                }

                payload[i] = (byte)((high << 4) | low);
            }

            data = payload;
            return true;
        }

        private static bool TryHexNibble(char value, out int result)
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
