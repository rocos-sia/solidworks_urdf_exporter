using SW2URDF.Utilities;
using System;
using System.IO;
using Xunit;

namespace SW2URDF.Test
{
    // These regressions run without opening a SolidWorks session.
    public class TestKinematics
    {
        [Theory]
        [InlineData(-90)]
        [InlineData(-89.999999)]
        [InlineData(0)]
        [InlineData(89.999999)]
        [InlineData(90)]
        public void RotationRoundTripsThroughBothPoles(double pitch)
        {
            const double d = Math.PI / 180;
            for (int roll = -180; roll < 180; roll += 15)
            for (int yaw = -180; yaw < 180; yaw += 15)
            {
                var rotation = MathOps.GetRotation(new[] { roll * d, pitch * d, yaw * d });
                var actual = MathOps.GetRotation(MathOps.GetRPY(rotation));
                Assert.True((actual - rotation).FrobeniusNorm() < 1e-9);
            }
        }

        [Theory]
        [InlineData(-1)]
        [InlineData(0.5)]
        [InlineData(double.NaN)]
        public void InvalidFrameIsRejected(double x)
        {
            var r = MathOps.GetRotation(new double[3]);
            r[0, 0] = x;
            Assert.Throws<ArgumentException>(() => MathOps.GetRPY(r));
        }

        [Fact]
        public void EmbeddedMeshTransformsNormalsAndVerticesDifferently()
        {
            var frame = MathOps.GetTransformation(new[] { 2.0, 3, 0 }, new[] { 0.0, 0, Math.PI / 2 });
            using (var stream = new MemoryStream())
            using (var writer = new BinaryWriter(stream))
            using (var reader = new BinaryReader(stream))
            {
                writer.Write(new byte[80]);
                writer.Write(2);
                for (int i = 0; i < 2; i++)
                {
                    foreach (float f in new float[] { 0, 1, 0, 2, 4, 0, 2, 4, 1, 3, 4, 0 }) writer.Write(f);
                    writer.Write((ushort)42);
                }
                BinaryStl.Localize(stream, frame.Inverse());
                stream.Position = 84;
                for (int i = 0; i < 2; i++)
                {
                    foreach (float f in new float[] { 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, -1, 0 })
                        Assert.Equal(f, reader.ReadSingle(), 5);
                    Assert.Equal(42, reader.ReadUInt16());
                }
                stream.SetLength(90);
                Assert.Throws<InvalidDataException>(() => BinaryStl.Localize(stream, null));
            }
        }
    }
}
