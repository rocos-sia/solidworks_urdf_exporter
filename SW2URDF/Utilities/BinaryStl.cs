using MathNet.Numerics.LinearAlgebra;
using System.IO;
using System.Text;

namespace SW2URDF.Utilities
{
    internal static class BinaryStl
    {
        // Binary STL stores a normal, three vertices and two attribute bytes per facet.
        internal static void Localize(Stream mesh, Matrix<double> transform)
        {
            using (var reader = new BinaryReader(mesh, Encoding.UTF8, true))
            using (var writer = new BinaryWriter(mesh, Encoding.UTF8, true))
            {
                mesh.Position = 80;
                uint count = reader.ReadUInt32();
                if (count == 0 || mesh.Length != 84L + 50L * count)
                    throw new InvalidDataException("Empty or invalid binary STL.");
                mesh.Position = 0;
                writer.Write(new byte[80]);
                if (transform == null) return;

                MathOps.ValidateRotation(transform);
                mesh.Position = 84;
                var facet = new float[12];
                for (uint face = 0; face < count; face++)
                {
                    for (int i = 0; i < facet.Length; i++) facet[i] = reader.ReadSingle();
                    mesh.Position -= 48;
                    for (int offset = 0; offset < 12; offset += 3)
                    {
                        for (int row = 0; row < 3; row++)
                        {
                            double value = offset == 0 ? 0 : transform[row, 3];
                            for (int k = 0; k < 3; k++) value += transform[row, k] * facet[offset + k];
                            writer.Write((float)value);
                        }
                    }
                    mesh.Position += 2;
                }
            }
        }
    }
}
