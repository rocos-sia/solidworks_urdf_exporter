using System;
using System.Collections.Generic;
using System.Collections.Specialized;
using System.Runtime.Serialization;
using System.Windows.Forms;

namespace SW2URDF.URDF
{
    [DataContract(IsReference = true, Namespace = "http://schemas.datacontract.org/2004/07/SW2URDF")]
    public class Axis : URDFElement
    {
        [DataMember]
        private readonly URDFAttribute XYZAttribute;

        private double[] XYZ
        {
            get => (double[])XYZAttribute.Value;
            set => XYZAttribute.Value = value;
        }

        public double[] GetXYZ()
        {
            return XYZ == null ? new double[3] : (double[])XYZ.Clone();
        }

        public void SetXYZ(double[] xyz)
        {
            XYZ = (double[])xyz.Clone();
        }

        internal static bool TryNormalize(double[] vector, out double[] unit)
        {
            unit = null;
            if (vector == null || vector.Length != 3) return false;
            double length = Math.Sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
            if (!(length > 1e-12) || double.IsInfinity(length)) return false;
            unit = Array.ConvertAll(vector, value => value / length);
            return true;
        }

        internal static double[] Normalize(double[] vector, string name)
        {
            if (!TryNormalize(vector, out var unit))
                throw new InvalidOperationException($"Invalid axis for {name}. Select a finite nonzero direction.");
            return unit;
        }

        internal bool IsValid => TryNormalize(XYZ, out _);

        public override bool ElementContainsData() => IsValid;

        public override void WriteURDF(System.Xml.XmlWriter writer)
        {
            XYZ = Normalize(XYZ, "URDF");
            base.WriteURDF(writer);
        }

        public double X
        {
            get => XYZ[0];
            set => XYZ[0] = value;
        }

        public double Y
        {
            get => XYZ[1];
            set => XYZ[1] = value;
        }

        public double Z
        {
            get => XYZ[2];
            set => XYZ[2] = value;
        }

        public Axis() : base("axis", false)
        {
            XYZAttribute = new URDFAttribute("xyz", true, new double[] { 0, 0, 0 });

            Attributes.Add(XYZAttribute);
        }

        public void FillBoxes(TextBox boxX, TextBox boxY, TextBox boxZ, string format)
        {
            string[] xyzText = XYZAttribute.GetTextArrayFromDoubleArray(format);
            if (xyzText != null)
            {
                boxX.Text = xyzText[0];
                boxY.Text = xyzText[1];
                boxZ.Text = xyzText[2];
            }
        }

        public void Update(TextBox boxX, TextBox boxY, TextBox boxZ)
        {
            var fields = new[] { boxX, boxY, boxZ };
            double[] values = new double[3];
            for (int i = 0; i < values.Length; i++)
            {
                if (!double.TryParse(fields[i].Text, System.Globalization.NumberStyles.Float,
                    URDFAttribute.URDFNumberFormat, out values[i]))
                {
                    XYZ = new double[3];
                    return;
                }
            }
            XYZ = values;
        }

        /// <summary>
        /// Axis is similar to Origin in that its attribute is stored as a double array.
        /// </summary>
        /// <param name="context"></param>
        /// <param name="dictionary"></param>
        public override void SetElementFromData(List<string> context, StringDictionary dictionary)
        {
            string typeName = GetType().Name;
            List<string> updatedContext = new List<string>(context) { typeName };

            double[] xyz = new double[3];
            
            string contextString = string.Join(".", updatedContext) + ".xyz";
            for (int i = 0; i < xyz.Length; i++)
            {
                string lookupString = contextString + "." + "xyz"[i];
                if (!dictionary.ContainsKey(lookupString))
                {
                    logger.Info("CSV file does not contain column for " + lookupString);
                    continue;
                }

                object value = URDFAttribute.GetValueFromString(dictionary[lookupString]);
                if (value != null && value.GetType() == typeof(double))
                {
                    xyz[i] = (double)value;
                }
            }

            XYZAttribute.Value = xyz;
        }
    }
}