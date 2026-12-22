using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.LinearAlgebra.Double;
using SW2URDF.UI;
using SW2URDF.URDF;
using SW2URDF.Utilities;
using System;
using System.Collections.Generic;
using System.Windows;

namespace SW2URDF.URDFExport
{
    // CAD references and STL files stay in the selected frames. Only the exported
    // link frame moves, so its geometry and outgoing joints need the inverse shift.
    internal sealed class PivotCorrections
    {
        private readonly Dictionary<Link, Vector<double>> offsets = new Dictionary<Link, Vector<double>>();
        private readonly List<Action<TemporaryAssemblyChanges>> restore = new List<Action<TemporaryAssemblyChanges>>();

        internal void Record(Link link, Matrix<double> assemblyFromJoint, double[] assemblyOffset)
        {
            var rotation = assemblyFromJoint.SubMatrix(0, 3, 0, 3);
            offsets.Add(link, rotation.Transpose() * new DenseVector(assemblyOffset));
        }

        internal bool ConfirmAndApply(IMessageBox dialog)
        {
            // Wait for the complete tree, including all direct children. Declining
            // any correction must leave even the previously accepted joints untouched.
            foreach (var item in offsets)
            {
                var joint = item.Key.Joint;
                string message = $"Joint {joint.Name} ({item.Key.Parent.Name} to {item.Key.Name})\n" +
                    $"{joint.CoordinateSystemName} is {item.Value.L2Norm() * 1000:G6} mm off " +
                    $"{joint.AxisName} (tolerance 0.01 mm).\n\n" +
                    "Move the exported pivot to the nearest point on this axis?\n" +
                    "Yes preserves the zero pose of meshes, centers of mass and child joints. " +
                    "The SolidWorks reference geometry stays unchanged.\n" +
                    "No stops the export so you can check the references.";
                if (dialog.Show(message, "URDF joint alignment", MessageBoxButton.YesNo) != MessageBoxResult.Yes)
                    return false;
            }

            foreach (var item in offsets)
            {
                Link link = item.Key;
                var local = item.Value;
                Logger.GetLogger().Info($"Aligning {link.Joint.Name} from {link.Joint.CoordinateSystemName} " +
                    $"to {link.Joint.AxisName}, shift in link frame (m) [{string.Join(", ", local.ToArray())}]");
                var parentFromJoint = MathOps.GetRotation(link.Joint.Origin.GetRPY()).SubMatrix(0, 3, 0, 3);
                Shift(link.Joint.Origin, parentFromJoint * local);
                Shift(link.Visual.Origin, -local);
                Shift(link.Collision.Origin, -local);
                Shift(link.Inertial.Origin, -local);
                foreach (var child in link.Children)
                    Shift(child.Joint.Origin, -local);
            }
            offsets.Clear();
            return true;
        }

        private void Shift(Origin origin, Vector<double> delta)
        {
            var before = origin.GetXYZ();
            var after = (new DenseVector(before) + delta).ToArray();
            restore.Add(preview =>
            {
                // Preserve edits made in the preview. Avoid round-off for unchanged fields.
                var current = origin.GetXYZ();
                if (preview != null)
                {
                    var saved = (double[])current.Clone();
                    preview.OnRestore(() => origin.SetXYZ(saved));
                }
                for (int i = 0; i < 3; i++)
                    current[i] = current[i] == after[i] ? before[i] : current[i] - delta[i];
                origin.SetXYZ(current);
            });
            origin.SetXYZ((double[])after.Clone());
        }

        // Adjacent corrections both translate the joint between them. Undo in reverse order.
        private void Undo(TemporaryAssemblyChanges preview)
        {
            for (int i = restore.Count - 1; i >= 0; i--) restore[i](preview);
        }

        internal void SaveInReferenceFrames(Action save)
        {
            using (var preview = new TemporaryAssemblyChanges())
            {
                Undo(preview);
                save();
            }
        }

        internal void Reset()
        {
            Undo(null);
            restore.Clear();
            offsets.Clear();
        }
    }
}
