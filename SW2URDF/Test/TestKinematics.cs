using SW2URDF.Utilities;
using SW2URDF.URDF;
using SW2URDF.URDFExport;
using System.Xml;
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
        [Theory]
        [InlineData("continuous", 0.0)]
        [InlineData("revolute", double.NaN)]
        [InlineData("prismatic", double.PositiveInfinity)]
        public void InvalidMotionCannotBeWritten(string type, double x)
        {
            var j = new Joint { Name = "bad", Type = type };
            j.Limit.Lower = -1;
            j.Limit.Upper = j.Limit.Effort = j.Limit.Velocity = 1;
            j.Axis.SetXYZ(new[] { x, 0.0, 0.0 });
            Assert.False(j.AreRequiredFieldsSatisfied());
            using (var writer = XmlWriter.Create(new StringWriter()))
                Assert.ThrowsAny<Exception>(() => j.WriteURDF(writer));
        }

        [Fact]
        public void JointWriterNormalizesOnlyMotionAxes()
        {
            var j = new Joint { Name = "move", Type = "continuous" };
            j.Axis.Z = -4;
            var xml = new StringWriter();
            using (var writer = XmlWriter.Create(xml)) j.WriteURDF(writer);
            Assert.Contains("xyz=\"0 0 -1\"", xml.ToString());
            j.Type = "fixed";
            j.Axis.Z = 0;
            Assert.True(j.AreRequiredFieldsSatisfied());
        }

        [Fact]
        public void ReverseTwiceRestoresLimitsCalibrationAndMimic()
        {
            var j = new Joint { Name = "drive", Type = "revolute" };
            j.Axis.Z = -1;
            j.Limit.Lower = -0.25;
            j.Limit.Upper = 1;
            j.Safety.SoftLower = -0.2;
            j.Safety.SoftUpper = 0.8;
            j.Calibration.Rising = 0.4;
            j.Mimic.JointName = "source";
            j.Mimic.Offset = 0.1;
            var follower = new Joint();
            follower.Mimic.JointName = j.Name;
            follower.Mimic.Multiplier = 2;
            follower.Mimic.Offset = 0.2;
            var all = new[] { j, follower };
            j.ReverseDirection(all);
            Assert.True(j.AxisReversed);
            Assert.Equal(1, j.Axis.Z);
            Assert.Equal(-1, j.Limit.Lower);
            Assert.Equal(0.25, j.Limit.Upper);
            Assert.Equal(-0.8, j.Safety.SoftLower);
            Assert.Equal(-0.4, j.Calibration.Falling);
            Assert.Equal(-1, j.Mimic.Multiplier);
            Assert.Equal(-0.1, j.Mimic.Offset);
            Assert.Equal(-2, follower.Mimic.Multiplier);
            Assert.Equal(0.2, follower.Mimic.Offset);
            j.ReverseDirection(all);
            Assert.False(j.AxisReversed);
            Assert.Equal(-0.25, j.Limit.Lower);
            Assert.Equal(1, j.Limit.Upper);
            Assert.Equal(2, follower.Mimic.Multiplier);
        }

        [Fact]
        public void ReversalSurvivesSavedConfiguration()
        {
            var joint = new Joint { Name = "shaft", Type = "continuous" };
            joint.Axis.X = 1;
            joint.ReverseDirection(new[] { joint });
            var serializer = new System.Runtime.Serialization.DataContractSerializer(typeof(Joint));
            using (var stream = new MemoryStream())
            {
                serializer.WriteObject(stream, joint);
                stream.Position = 0;
                var saved = (Joint)serializer.ReadObject(stream);
                Assert.True(saved.AxisReversed);
                Assert.Equal(-1, saved.Axis.X);
            }
        }

        [Theory]
        [InlineData(-0.000009)]
        [InlineData(-0.000011)]
        public void DirectionDoesNotFlipAcrossOldThreshold(double x)
        {
            var frame = MathOps.GetTransformation(new[] { 1.0, 2, 3 }, new[] { 0.0, Math.PI / 2, 0 });
            var axis = ExportHelper.ReferenceDirection(new[] { x, 0, 1, 0, 0, 0 }, frame,
                new[] { 1.0, 2, 3 }, "shaft");
            var local = ExportHelper.LocalDirection(axis, frame);
            Assert.True(local[2] > 0.99999);
            Assert.True(local[0] < 0);
        }

        [Fact]
        public void PivotMayMoveAlongAxisButNotAwayFromIt()
        {
            var frame = MathOps.GetTransformation(new[] { 1.0, 2, 3 }, new[] { 0.0, 0, Math.PI / 2 });
            var points = new[] { 1.0, 0, 0, 0, 0, 0 };
            var direction = ExportHelper.ReferenceDirection(points, frame, new[] { 1.0, 5, 3 }, "shaft");
            Assert.Equal(1, direction[1], 12);
            Assert.Throws<InvalidOperationException>(() =>
                ExportHelper.ReferenceDirection(points, frame, new[] { 1.01, 5, 3 }, "shaft"));
            Assert.Throws<InvalidOperationException>(() =>
                ExportHelper.ReferenceDirection(new double[6], frame, null, "shaft"));
        }
        [Fact]
        public void InstancePathsKeepNestedNamesDistinct()
        {
            var a = ExportHelper.GetComponentRefGeoNames("shaft <arm-1/wrist-1>");
            var b = ExportHelper.GetComponentRefGeoNames("shaft <arm-2/wrist-1>");
            Assert.Equal("shaft", a["geo"]);
            Assert.Equal("arm-1/wrist-1", a["component"]);
            Assert.NotEqual(a["component"], b["component"]);
            Assert.Equal("", ExportHelper.GetComponentRefGeoNames("shaft")["component"]);
        }

        [Fact]
        public void RejectAmbiguousOrFailedMotionWithoutOverwritingManualTypes()
        {
            Assert.Null(ExportHelper.SingleMotion(2, 0, 0, 0, 0));
            Assert.Null(ExportHelper.SingleMotion(0, 1, 1, 0, 0));
            Assert.Null(ExportHelper.SingleMotion(0, 1, 0, 1, 0));
            Assert.Equal("continuous", ExportHelper.SingleMotion(0, 1, 0, 0, 0));
            Assert.Equal("prismatic", ExportHelper.SingleMotion(0, 0, 0, 1, 0));
            Assert.Equal("revolute", ExportHelper.ResolveJointType("revolute", "continuous"));
            Assert.Throws<InvalidOperationException>(() => ExportHelper.ResolveJointType("prismatic", "continuous"));
        }

        [Fact]
        public void RestoreInReverseOrderEvenWhenMateRestoreFails()
        {
            string order = "";
            Assert.Throws<AggregateException>(() =>
            {
                using (var state = new TemporaryAssemblyChanges())
                {
                    state.OnRestore(() => order += "parent");
                    state.OnRestore(() => throw new InvalidOperationException());
                    state.OnRestore(() => order += "mate");
                }
            });
            Assert.Equal("mateparent", order);
        }

        [Fact]
        public void ValidateEveryJointBeforeWritingFiles()
        {
            var root = new Link();
            var fixedLink = new Link(root);
            root.Children.Add(fixedLink);
            fixedLink.Joint.Name = "fixture";
            fixedLink.Joint.Type = "fixed";
            var child = new Link(fixedLink);
            fixedLink.Children.Add(child);
            child.Joint.Name = "tool";
            child.Joint.Type = "continuous";
            Assert.Throws<InvalidOperationException>(() => ExportHelper.ValidateKinematics(root));
            child.Joint.Axis.X = -2;
            ExportHelper.ValidateKinematics(root);
            Assert.Equal(-1, child.Joint.Axis.X);
            child.Joint.Origin.Pitch = double.NaN;
            Assert.Throws<InvalidOperationException>(() => ExportHelper.ValidateKinematics(root));
            child.Joint.Origin.Pitch = 0;
            child.Joint.Type = "revolute";
            child.Joint.Limit.Lower = 1;
            child.Joint.Limit.Upper = -1;
            child.Joint.Limit.Effort = child.Joint.Limit.Velocity = 1;
            Assert.Throws<InvalidOperationException>(() => ExportHelper.ValidateKinematics(root));
        }
    }
}
