using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;
using SW2URDF.URDFExport;
using SW2URDF.Utilities;
using MathNet.Numerics.LinearAlgebra;
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Xml;
using Xunit;

namespace SW2URDF.Test
{
    [Collection("Requires SW Test Collection")]
    public class TestSolidWorksFrames
    {
        [Theory]
        [InlineData("3_DOF_ARM", 3)]
        [InlineData("4_WHEELER", 4)]
        [InlineData("ORIGINAL_3_DOF_ARM", 3)]
        public void CompareExportWithReference(string name, int joints)
        {
            var sw = (SldWorks)Marshal.GetActiveObject("SldWorks.Application");
            Assert.Equal(0, sw.GetDocumentCount());
            var root = System.Environment.GetEnvironmentVariable("SW2URDF_SAMPLE_DIR") ?? SW2URDFTest.GetExamplesDirectory();
            string folder = Path.Combine(root, name);
            string path = Path.Combine(folder, name + ".SLDASM");
            Assert.True(File.Exists(path));
            int errors = 0, warnings = 0;
            const swOpenDocOptions_e options = swOpenDocOptions_e.swOpenDocOptions_ReadOnly |
                swOpenDocOptions_e.swOpenDocOptions_Silent | swOpenDocOptions_e.swOpenDocOptions_OverrideDefaultLoadLightweight;
            ModelDoc2 doc = sw.OpenDoc6(path, (int)swDocumentTypes_e.swDocASSEMBLY, (int)options,
                "", ref errors, ref warnings);
            Assert.NotNull(doc);
            Assert.Equal(path, doc.GetPathName(), ignoreCase: true);
            var previous = URDFPackage.MessageBox;
            try
            {
                Assert.Equal(0, errors);
                var dialog = new Moq.Mock<UI.IMessageBox>();
                string message = "";
                dialog.Setup(d => d.Show(Moq.It.IsAny<string>())).Callback<string>(s => message = s);
                URDFPackage.MessageBox = dialog.Object;
                var helper = new ExportHelper(sw)
                {
                    PackageName = name + "_description",
                    SavePath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "samples", Guid.NewGuid().ToString("N"))
                };
                var tree = ConfigurationSerialization.LoadBaseNodeFromModel(doc, out bool error);
                Assert.False(error);
                var unresolved = new List<string>();
                CommonSwOperations.LoadSWComponents(doc, tree, unresolved);
                Assert.Empty(unresolved);
                Assert.True(helper.CreateRobotFromTreeView(tree), message);
                helper.ExportRobot();
                string package = helper.PackageName;
                string output = Path.Combine(helper.SavePath, package);
                var expected = new XmlDocument();
                var actual = new XmlDocument();
                expected.Load(Path.Combine(folder, package, "urdf", package + ".urdf"));
                actual.Load(Path.Combine(output, "urdf", package + ".urdf"));
                Assert.Equal(joints, actual.SelectNodes("/robot/joint").Count);
                bool embedded = name == "ORIGINAL_3_DOF_ARM";
                // For the original arm, the old STL files are in the Y-up assembly frame.
                // Use those as independent geometry checks, including the singular first joint.
                var assemblyFromLink = MathOps.GetRotation(new[] { -Math.PI / 2, 0, 0 });
                foreach (XmlElement joint in expected.SelectNodes("/robot/joint"))
                {
                    var match = actual.SelectSingleNode("/robot/joint[@name='" + joint.GetAttribute("name") + "']");
                    Assert.NotNull(match);
                    foreach (string field in new[] { "origin/@xyz", "origin/@rpy", "axis/@xyz" })
                    {
                        var reference = Triplet(joint, field);
                        var result = Triplet(match, field);
                        // The original arm was rounded to G5 and its first roll was off by pi.
                        if (embedded && field == "origin/@rpy" && joint.GetAttribute("name") == "joint1")
                            reference[0] -= Math.PI;
                        for (int i = 0; i < 3; i++)
                            Assert.InRange(Math.Abs(reference[i] - result[i]), 0, embedded ? 5e-5 : 1e-7);
                    }
                    if (embedded)
                    {
                        assemblyFromLink *= MathOps.GetTransformation(Triplet(match, "origin/@xyz"),
                            Triplet(match, "origin/@rpy"));
                        string mesh = match.SelectSingleNode("child/@link").Value + ".STL";
                        CompareBounds(Path.Combine(folder, package, "meshes", mesh),
                            Path.Combine(output, "meshes", mesh), assemblyFromLink);
                    }
                }
                var files = Directory.GetFiles(Path.Combine(output, "meshes"), "*.STL");
                Assert.Equal(joints + 1, files.Length);
                foreach (var file in files)
                {
                    Assert.True(new FileInfo(file).Length > 84);
                    if (!embedded || Path.GetFileName(file) == "base_link.STL")
                        CompareBounds(Path.Combine(folder, package, "meshes", Path.GetFileName(file)), file, null);
                }
            }
            finally
            {
                URDFPackage.MessageBox = previous;
                sw.CloseDoc(doc.GetTitle());
            }
        }

        private static void CompareBounds(string reference, string output, Matrix<double> transform)
        {
            var expected = MeshBounds(reference, null);
            var actual = MeshBounds(output, transform);
            // Different SolidWorks versions tessellate curved surfaces differently.
            for (int i = 0; i < 6; i++) Assert.InRange(Math.Abs(actual[i] - expected[i]), 0, 0.00005);
        }

        private static double[] MeshBounds(string file, Matrix<double> transform)
        {
            var bounds = new[] { double.MaxValue, double.MaxValue, double.MaxValue,
                double.MinValue, double.MinValue, double.MinValue };
            using (var reader = new BinaryReader(File.OpenRead(file)))
            {
                reader.BaseStream.Position = 80;
                uint count = reader.ReadUInt32();
                Assert.Equal(84L + 50L * count, reader.BaseStream.Length);
                for (uint i = 0; i < count; i++)
                {
                    reader.BaseStream.Position += 12;
                    for (int vertex = 0; vertex < 3; vertex++)
                    {
                        var point = Vector<double>.Build.DenseOfArray(new double[] {
                            reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle(), 1 });
                        if (transform != null) point = transform * point;
                        for (int k = 0; k < 3; k++)
                        {
                            bounds[k] = Math.Min(bounds[k], point[k]);
                            bounds[k + 3] = Math.Max(bounds[k + 3], point[k]);
                        }
                    }
                    reader.BaseStream.Position += 2;
                }
            }
            return bounds;
        }

        private static double[] Triplet(XmlNode joint, string path) =>
            joint.SelectSingleNode(path).Value.Split(' ').Select(v => double.Parse(v, CultureInfo.InvariantCulture)).ToArray();
    }
}
