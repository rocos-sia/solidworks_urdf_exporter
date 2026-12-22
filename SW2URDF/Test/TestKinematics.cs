using SW2URDF.Utilities;
using SW2URDF.URDF;
using SW2URDF.URDFExport;
using System.Xml;
using System;
using System.IO;
using Xunit;
using System.Windows;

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
        private static UI.IMessageBox Answers(params MessageBoxResult[] answers)
        {
            var mock = new Moq.Mock<UI.IMessageBox>(Moq.MockBehavior.Strict);
            var responses = new System.Collections.Generic.Queue<MessageBoxResult>(answers);
            mock.Setup(x => x.Show(Moq.It.IsAny<string>(), "URDF joint alignment", MessageBoxButton.YesNo))
                .Returns(() => responses.Dequeue());
            return mock.Object;
        }

        [Theory]
        [InlineData("revolute")]
        [InlineData("continuous")]
        public void ProjectOffsetPivotAndKeepGeometryInAssembly(string type)
        {
            var parent = new Link { Name = "parent" };
            var link = new Link(parent) { Name = "arm" };
            var child = new Link(link);
            parent.Children.Add(link);
            link.Children.Add(child);
            var joint = link.Joint;
            joint.Name = "hinge";
            joint.Type = type;
            joint.AxisName = "shaft";
            joint.CoordinateSystemName = "frame";
            joint.Limit.Lower = -0.5;
            joint.Limit.Upper = joint.Limit.Effort = joint.Limit.Velocity = 1;
            child.Joint.Name = "tool";
            child.Joint.Type = "fixed";
            var origin = new[] { 0.2, 0.3, 0.00045 };
            var parentFrame = MathOps.GetRotation(new[] { Math.PI / 2, 0, 0 });
            var frame = MathOps.GetTransformation(origin, new[] { 0.0, Math.PI / 2, 0 });
            var relative = parentFrame.Inverse() * frame;
            joint.Origin.SetXYZ(MathOps.GetXYZ(relative));
            joint.Origin.SetRPY(MathOps.GetRPY(relative));

            // The component's +Y direction is -X in the assembly. The pivot is
            // 0.15 mm below the line, and +Z in the assembly is -X in the link.
            var axisFrame = MathOps.GetTransformation(new[] { 0.0, 0.3, 0.0006 }, new[] { 0.0, 0, Math.PI / 2 });
            var plan = new PivotCorrections();
            var axis = ExportHelper.ReferenceDirection(new[] { 0.0, 1, 0, 0, 0, 0 }, axisFrame,
                origin, joint.AxisName, shift => plan.Record(link, frame, shift));
            joint.Axis.SetXYZ(ExportHelper.LocalDirection(axis, frame));
            var attachments = new[] { link.Visual.Origin, link.Collision.Origin, link.Inertial.Origin, child.Joint.Origin };
            for (int i = 0; i < attachments.Length; i++)
                attachments[i].SetXYZ(new[] { 0.02 * i, 0.1, 0.04 });

            var before = joint.Origin.GetXYZ();
            Assert.True(plan.ConfirmAndApply(Answers(MessageBoxResult.Yes)));
            ExportHelper.ValidateKinematics(parent);
            var projected = parentFrame * MathOps.GetTransformation(joint.Origin.GetXYZ(), joint.Origin.GetRPY());
            Assert.Equal(0.2, projected[0, 3], 12);
            Assert.Equal(0.3, projected[1, 3], 12);
            Assert.Equal(0.0006, projected[2, 3], 12);
            Assert.Equal(-1, joint.Axis.Z, 12);
            Assert.Equal(-0.5, joint.Limit.Lower);
            for (int i = 0; i < attachments.Length; i++)
            {
                var expected = frame * MathOps.GetTranslation(new[] { 0.02 * i, 0.1, 0.04 });
                var actual = projected * MathOps.GetTranslation(attachments[i].GetXYZ());
                Assert.True((actual - expected).FrobeniusNorm() < 1e-12);
            }

            var corrected = joint.Origin.GetXYZ();
            link.Visual.Origin.Y = 0.25;
            Assert.Throws<IOException>(() => plan.SaveInReferenceFrames(() =>
            {
                Assert.Equal(before, joint.Origin.GetXYZ());
                Assert.Equal(0, link.Visual.Origin.X);
                Assert.Equal(0.25, link.Visual.Origin.Y);
                throw new IOException("save failed");
            }));
            Assert.Equal(corrected, joint.Origin.GetXYZ());
            Assert.Equal(0.00015, link.Visual.Origin.X, 12);
            plan.Reset();
            Assert.Equal(before, joint.Origin.GetXYZ());
            Assert.Equal(0, link.Visual.Origin.X);
            Assert.Equal(0.25, link.Visual.Origin.Y);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AdjacentCorrectionsAreAtomicAndDoNotAccumulate(bool accept)
        {
            var parent = new Link(new Link());
            var child = new Link(parent);
            parent.Children.Add(child);
            var plan = new PivotCorrections();
            var frame = MathOps.GetRotation(new double[3]);
            for (int i = 0; i < 2; i++)
            {
                plan.Record(parent, frame, new[] { 0.001, 0, 0 });
                plan.Record(child, frame, new[] { 0.004, 0, 0 });
                var dialog = Answers(MessageBoxResult.Yes, accept ? MessageBoxResult.Yes : MessageBoxResult.No);
                Assert.Equal(accept, plan.ConfirmAndApply(dialog));
                Assert.Equal(accept ? 0.001 : 0, parent.Joint.Origin.X, 12);
                Assert.Equal(accept ? 0.003 : 0, child.Joint.Origin.X, 12);
                Assert.Equal(accept ? -0.004 : 0, child.Collision.Origin.X, 12);
                plan.SaveInReferenceFrames(() => Assert.Equal(0, child.Joint.Origin.X));
                Assert.Equal(accept ? 0.003 : 0, child.Joint.Origin.X, 12);
                plan.Reset();
                Assert.Equal(0, parent.Joint.Origin.X);
                Assert.Equal(0, child.Joint.Origin.X);
            }
        }

        [Fact]
        public void NeverOfferCorrectionForInvalidOrWithinToleranceOrigins()
        {
            var frame = MathOps.GetRotation(new double[3]);
            var points = new[] { 1.0, 0, 0, 0, 0, 0 };
            Action<double[]> unexpected = _ => throw new Exception("Unexpected correction");
            ExportHelper.ReferenceDirection(points, frame, new[] { 2.0, 1e-5, 0 }, "axis", unexpected);
            ExportHelper.ReferenceDirection(points, frame, null, "axis", unexpected);
            Assert.Throws<InvalidOperationException>(() => ExportHelper.ReferenceDirection(
                points, frame, new[] { 0.0, double.NaN, 0 }, "axis", unexpected));
            Assert.Throws<InvalidOperationException>(() => ExportHelper.ReferenceDirection(
                new double[6], frame, new double[3], "axis", unexpected));
        }

        [Fact]
        public void CorrectedOriginsReachUrdfAndCsvButNotSavedConfiguration()
        {
            var robot = new Robot { Name = "fixture" };
            var root = robot.BaseLink;
            root.Name = "base";
            var link = new Link(root) { Name = "arm" };
            root.Children.Add(link);
            link.Joint.Name = "hinge";
            link.Joint.Parent.Name = root.Name;
            link.Joint.Child.Name = link.Name;
            link.Joint.Type = "continuous";
            link.Joint.Axis.X = -1;
            link.Joint.Origin.Z = 0.00045;
            var plan = new PivotCorrections();
            plan.Record(link, MathOps.GetRotation(new double[3]), new[] { 0.0, 0, 0.00015 });
            Assert.True(plan.ConfirmAndApply(Answers(MessageBoxResult.Yes)));
            plan.SaveInReferenceFrames(() =>
            {
                var serializer = new System.Runtime.Serialization.DataContractSerializer(typeof(Link));
                using (var stream = new MemoryStream())
                {
                    serializer.WriteObject(stream, root);
                    stream.Position = 0;
                    var saved = ((Link)serializer.ReadObject(stream)).Children[0];
                    Assert.Equal(0.00045, saved.Joint.Origin.Z);
                    Assert.Equal(0, saved.Visual.Origin.Z);
                }
            });

            var xml = new StringWriter();
            using (var writer = XmlWriter.Create(xml)) robot.WriteURDF(writer);
            var doc = new XmlDocument { XmlResolver = null };
            doc.LoadXml(xml.ToString());
            Assert.Equal("0 0 0.0006", doc.SelectSingleNode("//joint/origin/@xyz").Value);
            foreach (string tag in new[] { "visual", "collision", "inertial" })
                Assert.Equal("0 0 -0.00015", doc.SelectSingleNode($"//link[@name='arm']/{tag}/origin/@xyz").Value);

            string path = Path.GetTempFileName();
            try
            {
                URDFExport.CSV.ImportExport.WriteRobotToCSV(robot, path);
                using (var stream = File.OpenRead(path))
                {
                    var row = URDFExport.CSV.ImportExport.LoadURDFRobotFromCSV(stream)[1];
                    Assert.Equal(0.0006, row.Joint.Origin.Z, 12);
                    Assert.Equal(-0.00015, row.Visual.Origin.Z, 12);
                    Assert.Equal(-0.00015, row.Collision.Origin.Z, 12);
                    Assert.Equal(-0.00015, row.Inertial.Origin.Z, 12);
                }
            }
            finally { File.Delete(path); }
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
