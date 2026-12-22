/*
Copyright (c) 2015 Stephen Brawner

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
*/

using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.LinearAlgebra.Double;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;
using SW2URDF.URDF;
using SW2URDF.Utilities;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows;

namespace SW2URDF.URDFExport
{
    public partial class ExportHelper
    {
        private string referenceSketchName;
        internal readonly PivotCorrections Pivots = new PivotCorrections();

        #region SW to Robot and link methods

        //Used right now only by the Part Exporter, but this starts the building of the robot
        public void CreateRobotFromActiveModel()
        {
            URDFRobot = new Robot();
            URDFRobot.Name = ActiveSWModel.GetTitle();

            Configuration swConfig = ActiveSWModel.ConfigurationManager.ActiveConfiguration;
            foreach (string state in swConfig.GetDisplayStates())
            {
                if (state.Equals("URDF Export"))
                {
                    swConfig.ApplyDisplayState("URDF Export");
                }
            }

            //Each Robot contains a single base link, build this link
            Link baseLink = CreateBaseLinkFromActiveModel();
            URDFRobot.SetBaseLink(baseLink);
        }

        // This method now only works for the part exporter
        private Link CreateBaseLinkFromActiveModel()
        {
            // If the model is a part
            if (ActiveSWModel.GetType() == (int)swDocumentTypes_e.swDocPART)
            {
                return CreateLinkFromPartModel(ActiveSWModel);
            }
            return null;
        }

        // This creates a Link from a Part ModelDoc. It basically just extracts the material
        // properties and saves them to the appropriate fields.
        private static Link CreateLinkFromPartModel(ModelDoc2 swModel)
        {
            Link Link = new Link(null);
            Link.Name = swModel.GetTitle();

            Link.isFixedFrame = false;

            //Get link properties from SolidWorks part
            IMassProperty swMass = swModel.Extension.CreateMassProperty();
            Link.Inertial.Mass.Value = swMass.Mass;

            // returned as double with values [Lxx, Lxy, Lxz, Lyx, Lyy, Lyz, Lzx, Lzy, Lzz]
            double[] moment = swMass.GetMomentOfInertia(
                (int)swMassPropertyMoment_e.swMassPropertyMomentAboutCenterOfMass);
            Link.Inertial.Inertia.SetMomentMatrix(moment);

            double[] centerOfMass = swMass.CenterOfMass;
            Link.Inertial.Origin.SetXYZ(centerOfMass);
            Link.Inertial.Origin.SetRPY(new double[3] { 0, 0, 0 });

            // Will this ever not be zeros?
            Link.Visual.Origin.SetXYZ(new double[3] { 0, 0, 0 });
            Link.Visual.Origin.SetRPY(new double[3] { 0, 0, 0 });
            Link.Collision.Origin.SetXYZ(new double[3] { 0, 0, 0 });
            Link.Collision.Origin.SetRPY(new double[3] { 0, 0, 0 });

            // [ R, G, B, Ambient, Diffuse, Specular, Shininess, Transparency, Emission ]
            double[] values = swModel.MaterialPropertyValues;
            Link.Visual.Material.Color.Red = values[0];
            Link.Visual.Material.Color.Green = values[1];
            Link.Visual.Material.Color.Blue = values[2];
            Link.Visual.Material.Color.Alpha = 1.0 - values[7];
            Link.Visual.Material.Name = "material_" + Link.Name;

            return Link;
        }

        //This is only used by the Part Exporter, but it localizes the link to the Origin_global
        // coordinate system
        private static void LocalizeLink(Link Link, Matrix<double> GlobalTransform)
        {
            Matrix<double> GlobalTransformInverse = GlobalTransform.Inverse();
            Matrix<double> linkCoMTransform = MathOps.GetTranslation(Link.Inertial.Origin.GetXYZ());
            Matrix<double> localLinkCoMTransform = GlobalTransformInverse * linkCoMTransform;

            Matrix<double> linkVisualTransform =
                MathOps.GetTransformation(Link.Visual.Origin.GetXYZ(), Link.Visual.Origin.GetRPY());
            Matrix<double> localVisualTransform = GlobalTransformInverse * linkVisualTransform;

            Matrix<double> linkCollisionTransform =
                MathOps.GetTransformation(Link.Collision.Origin.GetXYZ(), Link.Collision.Origin.GetRPY());
            Matrix<double> localCollisionTransform =
                GlobalTransformInverse * linkCollisionTransform;

            // The linear array in Link.Inertial.Inertia.Moment is in row major order, but this
            // matrix constructor uses column major order. It's a rotation matrix, so this
            // shouldn't matter. If it does, just transpose linkGlobalMomentInertia. These three
            // matrices are 3x3 as opposed to the 4x4 transformation matrices above.
            // You're welcome for the confusion.
            Matrix<double> linkGlobalMomentInertia =
                new DenseMatrix(3, 3, Link.Inertial.Inertia.GetMoment());
            Matrix<double> GlobalRotMat =
                GlobalTransform.SubMatrix(0, 3, 0, 3);
            Matrix<double> linkLocalMomentInertia =
                GlobalRotMat * linkGlobalMomentInertia * GlobalRotMat.Transpose();

            Link.Inertial.Origin.SetXYZ(MathOps.GetXYZ(localLinkCoMTransform));
            Link.Inertial.Origin.SetRPY(new double[] { 0, 0, 0 });

            // Wait are you saying that even though the matrix was trasposed from column major
            // order, you are writing it in row-major order here. Yes, yes I am.
            double[] moment = linkLocalMomentInertia.ToRowMajorArray();
            Link.Inertial.Inertia.SetMomentMatrix(moment);

            Link.Collision.Origin.SetXYZ(MathOps.GetXYZ(localCollisionTransform));
            Link.Collision.Origin.SetRPY(MathOps.GetRPY(localCollisionTransform));

            Link.Visual.Origin.SetXYZ(MathOps.GetXYZ(localVisualTransform));
            Link.Visual.Origin.SetRPY(MathOps.GetRPY(localVisualTransform));
        }

        // The one used by the Assembly Exporter
        public bool CreateRobotFromTreeView(LinkNode baseNode)
        {
            Pivots.Reset();
            URDFRobot = new Robot();

            progressBar.Start(0, CommonSwOperations.GetCount(baseNode.Nodes) + 1, "Building links");
            int count = 0;

            progressBar.UpdateProgress(count);
            progressBar.UpdateTitle("Building link: " + baseNode.Name);
            
            Link baseLink;
            try
            {
                baseLink = CreateLink(baseNode, 1);
                if (!Pivots.ConfirmAndApply(URDFPackage.MessageBox))
                {
                    logger.Info("Export canceled at joint alignment");
                    Pivots.Reset();
                    return false;
                }
            }
            catch (Exception exception)
            {
                Pivots.Reset();
                logger.Error("Cannot build robot", exception);
                URDFPackage.MessageBox.Show("URDF export: " + exception.Message);
                return false;
            }
            finally
            {
                progressBar.End();
            }
            URDFRobot.SetBaseLink(baseLink);
            baseNode.Link = baseLink;
            return true;
        }

        private Link CreateBaseLinkFromComponents(LinkNode node)
        {
            if (node.Link.Joint.CoordinateSystemName == "Automatically Generate")
            {
                CreateBaseRefOrigin(true);
                node.Link.Joint.CoordinateSystemName = "Origin_global";
            }
            return CreateLinkFromComponents(null, node);
        }

        //Method which builds an entire link and iterates through.
        private Link CreateLink(LinkNode node, int count)
        {
            progressBar.UpdateTitle("Building link: " + node.Name);
            progressBar.UpdateProgress(count);
            Link link;
            if (node.IsBaseNode)
            {
                link = CreateBaseLinkFromComponents(node);
                URDFRobot.SetBaseLink(link);
            }
            else
            {
                LinkNode parentNode = (LinkNode)node.Parent;
                link = CreateLinkFromComponents(parentNode.Link, node);
            }
            node.Link = link;
            // Reset list of children, don't worry the links that were saved are still attached to the child nodes
            link.Children.Clear();
            foreach (LinkNode child in node.Nodes)
            {
                link.Children.Add(CreateLink(child, count + 1));
            }
            return link;
        }

        /// <summary>
        /// Gets the Moment of Inertia of specific component bodies with respect to the coordinate system.
        /// This reuses some code with other methods because creating the mass property has to happen every time
        /// </summary>
        /// <param name="bodies">Component Bodies with which to get the MOI</param>
        /// <param name="coordinateSystemTransform">The coordinate system to take the MOI with respect to</param>
        /// <returns>Moment of Inertia array</returns>
        private double[] GetComponentsMomentOfInertia(List<Body2> bodies, MathTransform coordinateSystemTransform)
        {
            MassProperty swMass = ActiveSWModel.Extension.CreateMassProperty();
            swMass.SetCoordinateSystem(coordinateSystemTransform);
            bool bRet = swMass.AddBodies(bodies.ToArray());
            if (!bRet)
            {
                throw new Exception("Failed to add bodies to swMass");
            }

            return (double[])swMass.GetMomentOfInertia(
            (int)swMomentsOfInertiaReferenceFrame_e.swMomentsOfInertiaReferenceFrame_CenterOfMass);
        }

        /// <summary>
        /// Gets the components mass. This reuses some code with other methods because creating the
        /// mass property has to happen every time
        /// </summary>
        /// <param name="bodies">Component Bodies with which to get the mass</param>
        /// <returns>Mass value of component bodies</returns>
        private double GetCompomentsMass(List<Body2> bodies)
        {
            MassProperty swMass = ActiveSWModel.Extension.CreateMassProperty();
            bool bRet = swMass.AddBodies(bodies.ToArray());
            if (!bRet)
            {
                throw new Exception("Failed to add bodies to swMass");
            }
            return swMass.Mass;
        }

        /// <summary>
        /// Gets the Center of Mass with respect to the coordinate system. This reuses some code
        /// with other similar methods because creating the mass property has to happen every time.
        /// </summary>
        /// <param name="bodies">Component bodies with which to get the mass</param>
        /// <param name="coordinateSystemTransform">Coordinate system take get the centor of mess with respect to</param>
        /// <returns>3D double array of center of mass</returns>
        private double[] GetCompomentsCenterOfMass(List<Body2> bodies, MathTransform coordinateSystemTransform)
        {
            MassProperty swMass = ActiveSWModel.Extension.CreateMassProperty();
            swMass.SetCoordinateSystem(coordinateSystemTransform);
            bool bRet = swMass.AddBodies(bodies.ToArray());
            if (!bRet)
            {
                throw new Exception("Failed to add bodies to swMass");
            }
            return swMass.CenterOfMass;
        }

        private void ComputeInertialProperties(Link link)
        {
            // Get the SolidWorks MathTransform that corresponds to the child coordinate system
            MathTransform jointTransform = GetCoordinateSystemTransform(link.Joint.CoordinateSystemName);
            List<Body2> bodies = GetBodies(link.SWComponents);

            double[] moment = GetComponentsMomentOfInertia(bodies, jointTransform);
            link.Inertial.Inertia.SetMomentMatrix(moment);

            link.Inertial.Mass.Value = GetCompomentsMass(bodies);

            double[] centerOfMass = GetCompomentsCenterOfMass(bodies, jointTransform);
            link.Inertial.Origin.SetXYZ(centerOfMass);
            link.Inertial.Origin.SetRPY(new double[3] { 0, 0, 0 });
        }

        private static void ComputeVisualCollisionProperties(Link link)
        {
            link.Visual.Origin.SetXYZ(new double[3] { 0, 0, 0 });
            link.Visual.Origin.SetRPY(new double[3] { 0, 0, 0 });
            link.Collision.Origin.SetXYZ(new double[3] { 0, 0, 0 });
            link.Collision.Origin.SetRPY(new double[3] { 0, 0, 0 });

            if (link.SWComponents.Count == 0)
            {
                return;
            }

            ModelDoc2 mainCompdoc = link.SWComponents[0].GetModelDoc2();

            // [ R, G, B, Ambient, Diffuse, Specular, Shininess, Transparency, Emission ]
            double[] values = mainCompdoc.MaterialPropertyValues;
            link.Visual.Material.Color.Red = values[0];
            link.Visual.Material.Color.Green = values[1];
            link.Visual.Material.Color.Blue = values[2];
            link.Visual.Material.Color.Alpha = 1.0 - values[7];
        }

        //Method which builds a single link
        private Link CreateLinkFromComponents(Link parent, LinkNode node)
        {
            node.Link.Parent = parent;
            if (!node.Link.SWComponents.Contains(node.Link.SWMainComponent))
                node.Link.SWMainComponent = node.Link.SWComponents.FirstOrDefault();

            if (parent != null && ComputeJointKinematics)
            {
                logger.Info("Creating joint " + node.Link.Name);
                try
                {
                    CreateJoint(parent, node.Link);
                }
                catch (Exception error)
                {
                    throw new InvalidOperationException($"Joint {node.Link.Joint.Name} ({parent.Name} to " +
                        $"{node.Link.Name}): {error.Message}", error);
                }
            }

            if (ComputeInertialValues)
            {
                ComputeInertialProperties(node.Link);
            }

            if (ComputeVisualCollision)
            {
                ComputeVisualCollisionProperties(node.Link);
            }

            return node.Link;
        }

        private List<Body2> GetBodies(List<Component2> components)
        {
            List<Body2> bodies = new List<Body2>();
            foreach (Component2 comp in components)
            {
                // Retrieving the Body2 bodies of the component. Also need to recur through the assembly tree
                object[] componentBodies =
                    (object[])comp.GetBodies3((int)swBodyType_e.swSolidBody, out _);
                if (componentBodies != null)
                {
                    foreach (Body2 obj in componentBodies)
                    {
                        bodies.Add(obj);
                    }
                }
                object[] children = comp.GetChildren();
                if (children != null)
                {
                    List<Component2> childComponents = new List<Component2>();
                    foreach (Component2 child in children)
                    {
                        childComponents.Add(child);
                    }
                    bodies.AddRange(GetBodies(childComponents));
                }
            }
            return bodies;
        }

        #endregion SW to Robot and link methods

        #region Joint methods

        //Base method for constructing a joint from a parent link and child link.
        private void CreateJoint(Link parent, Link child)
        {
            Joint joint = child.Joint;
            string coordSysName = joint.CoordinateSystemName;
            string axisName = joint.AxisName;
            if (child.isFixedFrame) joint.Type = "fixed";
            joint.Parent.Name = parent.Name;
            joint.Child.Name = child.Name;
            string requested = joint.Type;
            bool autoFrame = coordSysName == "Automatically Generate";
            bool autoAxis = axisName == "Automatically Generate" && requested != "fixed";
            if (requested != "Automatically Detect" && !Joint.AvailableTypes.Contains(requested))
                throw new InvalidOperationException("Choose a valid joint type.");
            if (requested == "fixed")
            {
                if (autoFrame)
                {
                    var pose = child.SWMainComponent?.Transform2;
                    if (pose == null) throw new InvalidOperationException("Missing component for " + joint.Name);
                    joint.Origin.SetXYZ(MathOps.GetXYZ(pose));
                    joint.Origin.SetRPY(MathOps.GetRPY(pose));
                }
            }
            else if (autoFrame || autoAxis || requested == "Automatically Detect")
            {
                if (!EstimateGlobalJointFromComponents(parent, child))
                    throw new InvalidOperationException($"Cannot infer {joint.Name}. Provide a single free " +
                        "degree of freedom or select the type, coordinate system and axis explicitly.");
                joint.Type = ResolveJointType(requested, joint.Type);
            }
            if (autoFrame || (autoAxis && joint.RequiresAxis))
                referenceSketchName = referenceSketchName ?? Setup3DSketch();

            if (autoFrame)
            {
                child.Joint.CoordinateSystemName = "Origin_" + child.Joint.Name;
                ActiveSWModel.ClearSelection2(true);
                int i = 2;
                while (ActiveSWModel.Extension.SelectByID2(
                    child.Joint.CoordinateSystemName, "COORDSYS", 0, 0, 0, false, 0, null, 0))
                {
                    ActiveSWModel.ClearSelection2(true);
                    child.Joint.CoordinateSystemName =
                        "Origin_" + child.Joint.Name + i.ToString();
                    i++;
                }

                CreateRefOrigin(child.Joint);
            }

            double[] inferredAxis = null;
            if (autoAxis && joint.RequiresAxis)
            {
                child.Joint.AxisName = "Axis_" + child.Joint.Name;
                ActiveSWModel.ClearSelection2(true);
                int i = 2;
                while (ActiveSWModel.Extension.SelectByID2(
                    child.Joint.AxisName, "AXIS", 0, 0, 0, false, 0, null, 0))
                {
                    ActiveSWModel.ClearSelection2(true);
                    child.Joint.AxisName = "Axis_" + child.Joint.Name + i.ToString();
                    i++;
                }
                inferredAxis = Axis.Normalize(joint.Axis.GetXYZ(), joint.Name);
                CreateRefAxis(joint);
            }

            EstimateGlobalJointFromRefGeometry(child);
            if (inferredAxis != null)
            {
                // A reference line may come back with its endpoints exchanged by CAD.
                var actual = child.Joint.Axis.GetXYZ();
                double dot = inferredAxis.Zip(actual, (a, b) => a * b).Sum();
                if (Math.Abs(dot) < 1 - 1e-7)
                    throw new InvalidOperationException("Generated axis disagrees with motion for " + child.Joint.Name);
                if (dot < 0) child.Joint.AxisReversed = !child.Joint.AxisReversed;
            }
            if (child.Joint.RequiresAxis && child.Joint.AxisReversed)
                child.Joint.Axis.SetXYZ(Array.ConvertAll(child.Joint.Axis.GetXYZ(), value => -value));

            LocalizeJoint(joint, parent.Joint.CoordinateSystemName);
        }

        // Creates a Reference Coordinate System in the SolidWorks Model to symbolize the joint location
        private void CreateRefOrigin(Joint Joint)
        {
            CreateRefOrigin(Joint.Origin, Joint.CoordinateSystemName);
        }

        // Creates a Reference Coordinate System in the SolidWorks Model to symbolize the joint location
        private void CreateRefOrigin(Origin Origin, string CoordinateSystemName)
        {
            // Adds the sketch segments and point to the 3D sketch. The sketchEnties are the actual
            // items created (and their locations)
            object[] sketchEntities = AddSketchGeometry(Origin);

            SketchPoint OriginPoint = (SketchPoint)sketchEntities[0];
            SketchSegment xaxis = (SketchSegment)sketchEntities[1];
            SketchSegment yaxis = (SketchSegment)sketchEntities[2];

            double originX = (double)sketchEntities[3]; //OriginPoint X
            double originY = (double)sketchEntities[4];
            double originZ = (double)sketchEntities[5];

            double xAxisX = (double)sketchEntities[6];
            double xAxisY = (double)sketchEntities[7];
            double xAxisZ = (double)sketchEntities[8];

            double yAxisX = (double)sketchEntities[9];
            double yAxisY = (double)sketchEntities[10];
            double yAxisZ = (double)sketchEntities[11];

            ActiveSWModel.ClearSelection2(true);
            SelectionMgr selectionManager = ActiveSWModel.SelectionManager;
            SelectData data = selectionManager.CreateSelectData();

            // First select the origin
            bool SelectedOrigin = false;
            bool SelectedXAxis = false;
            bool SelectedYAxis = false;
            if (OriginPoint != null)
            {
                data.Mark = 1;
                SelectedOrigin = OriginPoint.Select4(true, data);
            }
            if (!SelectedOrigin)
            {
                ActiveSWModel.Extension.SelectByID2(
                    "", "EXTSKETCHPOINT", originX, originY, originZ, true, 1, null, 0);
            }

            // Second, select the xaxis
            if (xaxis != null)
            {
                data.Mark = 2;
                SelectedXAxis = xaxis.Select4(true, data);
            }
            if (!SelectedXAxis)
            {
               ActiveSWModel.Extension.SelectByID2
                 ("", "EXTSKETCHPOINT", xAxisX, xAxisY, xAxisZ, true, 2, null, 0);
            }

            // Third, select the yaxis
            if (yaxis != null)
            {
                data.Mark = 4;
                SelectedYAxis = yaxis.Select4(true, data);
            }
            if (!SelectedYAxis)
            {
                ActiveSWModel.Extension.SelectByID2(
                    "", "EXTSKETCHPOINT", yAxisX, yAxisY, yAxisZ, true, 4, null, 0);
            }

            //From the selected items, insert a coordinate system.
            Feature coordinates =
                ActiveSWModel.FeatureManager.InsertCoordinateSystem(false, false, false);
            if (coordinates == null)
                throw new InvalidOperationException("Cannot create frame " + CoordinateSystemName);
            coordinates.Name = CoordinateSystemName;
        }

        //Creates the Origin_global coordinate system
        private void CreateBaseRefOrigin(bool zIsUp)
        {
            if (!ActiveSWModel.Extension.SelectByID2(
                    "Origin_global", "COORDSYS", 0, 0, 0, false, 0, null, 0))
            {
                Joint Joint = new Joint();
                if (zIsUp)
                {
                    Joint.Origin.SetRPY(new double[] { -Math.PI / 2, 0, 0 });
                }
                else
                {
                    Joint.Origin.SetRPY(new double[] { 0, 0, 0 });
                }
                Joint.Origin.SetXYZ(new double[] { 0, 0, 0 });
                Joint.CoordinateSystemName = "Origin_global";
                if (referenceSketchName == null)
                {
                    referenceSketchName = Setup3DSketch();
                }
                CreateRefOrigin(Joint);
            }
        }

        // Creates a Reference Axis to be used to calculate the joint axis
        private void CreateRefAxis(Joint Joint)
        {
            //Adds sketch segment
            SketchSegment rotaxis = AddSketchGeometry(Joint.Axis, Joint.Origin);
            Feature feature = rotaxis == null ? null : InsertAxis(rotaxis);
            if (feature == null) throw new InvalidOperationException("Cannot create axis " + Joint.AxisName);
            feature.Name = Joint.AxisName;
        }

        // Takes a links joint and calculates the local transform from the global transforms of
        // the parent and child. It also converts the axis to local values
        private void LocalizeJoint(Joint Joint, string parentCoordsysName)
        {
            MathTransform parentTransform = GetCoordinateSystemTransform(parentCoordsysName);
            
            Matrix<double> ParentJointGlobalTransform =
                MathOps.GetTransformation(parentTransform);
            MathTransform coordsysTransform =
                GetCoordinateSystemTransform(Joint.CoordinateSystemName);
           
            //Transform from global origin to child joint
            Matrix<double> ChildJointGlobalTransform =
                MathOps.GetTransformation(coordsysTransform);
            Matrix<double> ChildJointOrigin =
                ParentJointGlobalTransform.Inverse() * ChildJointGlobalTransform;
            
            //Localize the axis to the Link's coordinate system.
            if (Joint.RequiresAxis)
                Joint.Axis.SetXYZ(LocalizeAxis(Joint.Axis.GetXYZ(), coordsysTransform));

            // Get the array values and threshold them so small values are set to 0.
            Joint.Origin.SetXYZ(MathOps.GetXYZ(ChildJointOrigin));
            Joint.Origin.SetXYZ(MathOps.Threshold(Joint.Origin.GetXYZ(), 1e-12));
            Joint.Origin.SetRPY(MathOps.GetRPY(ChildJointOrigin));
            Joint.Origin.SetRPY(MathOps.Threshold(Joint.Origin.GetRPY(), 1e-12));
        }

        // Funny method I created that inserts a RefAxis and then finds the reference to it.
        private Feature InsertAxis(SketchSegment axis)
        {
            //First select the axis
            SelectData data = ActiveSWModel.SelectionManager.CreateSelectData();
            axis.Select4(false, data);

            //Get the features before the axis is created
            object[] featuresBefore, featuresAfter;
            featuresBefore = ActiveSWModel.FeatureManager.GetFeatures(true);
            
            //Create the axis
            ActiveSWModel.InsertAxis2(true);

            //Get the features after the axis is created
            featuresAfter = ActiveSWModel.FeatureManager.GetFeatures(true);
            
            // If it was created, try to find it
            if (featuresBefore.Length < featuresAfter.Length)
            {
                //It was probably added at the end (hence .Reverse())
                foreach (Feature feat in featuresAfter.Reverse())
                {
                    //If the feature in featuresAfter is not in features before, its gotta be the
                    // axis we inserted
                    if (!featuresBefore.Contains(feat))
                    {
                        return feat;
                    }
                }
            }
            return null;
        }

        // Inserts a sketch into the main assembly and name it
        private string Setup3DSketch()
        {
            bool sketchExists =
                ActiveSWModel.Extension.SelectByID2(
                    "URDF Reference", "SKETCH", 0, 0, 0, false, 0, null, 0);
            ActiveSWModel.SketchManager.Insert3DSketch(true);
            ActiveSWModel.SketchManager.CreatePoint(0, 0, 0);
            IFeature sketch = (IFeature)ActiveSWModel.SketchManager.ActiveSketch;
            ActiveSWModel.SketchManager.Insert3DSketch(true);
            if (!sketchExists)
            {
                sketch.Name = "URDF Reference";
            }
            return sketch.Name;
        }

        // Adds lines and a point to create the entities for a reference coordinates
        private object[] AddSketchGeometry(Origin Origin)
        {
            //Find if the sketch exists first
            if (ActiveSWModel.SketchManager.ActiveSketch == null)
            {
                bool sketchExists =
                    ActiveSWModel.Extension.SelectByID2(
                        referenceSketchName, "SKETCH", 0, 0, 0, false, 0, null, 0);
                if (!sketchExists)
                {
                    throw new Exception("Reference sketch " + referenceSketchName + " does not exist");
                }
                ActiveSWModel.SketchManager.Insert3DSketch(true);
            }

            //Calculate the lines that need to be drawn
            Matrix<double> transform = MathOps.GetRotation(Origin.GetRPY());
            Matrix<double> Axes = 0.01 * DenseMatrix.CreateIdentity(4);
            Matrix<double> tA = transform * Axes;

            // origin at X, Y, Z
            SketchPoint OriginPoint = ActiveSWModel.SketchManager.CreatePoint(Origin.X,
                                                                      Origin.Y,
                                                                      Origin.Z);

            // xAxis is a 1cm line from the origin in the direction of the xaxis of the coordinate system
            SketchSegment XAxis = ActiveSWModel.SketchManager.CreateLine(Origin.X,
                                                                         Origin.Y,
                                                                         Origin.Z,
                                                                         Origin.X + tA[0, 0],
                                                                         Origin.Y + tA[1, 0],
                                                                         Origin.Z + tA[2, 0]);
            XAxis.ConstructionGeometry = true;

            //yAxis is a 1cm line from the origin in the direction of the yaxis of the coordinate system
            SketchSegment YAxis = ActiveSWModel.SketchManager.CreateLine(Origin.X,
                                                                         Origin.Y,
                                                                         Origin.Z,
                                                                         Origin.X + tA[0, 1],
                                                                         Origin.Y + tA[1, 1],
                                                                         Origin.Z + tA[2, 1]);
            YAxis.ConstructionGeometry = true;

            //Close the sketch
            if (ActiveSWModel.SketchManager.ActiveSketch != null)
            {
                ActiveSWModel.SketchManager.Insert3DSketch(true);
            }
            // Return an array of objects representing the sketch items that were just inserted,
            // as well as the actual locations of those objecs (aids selection).
            return new object[] { OriginPoint, XAxis, YAxis,
                Origin.X, Origin.Y, Origin.Z,
                Origin.X + tA[0, 0], Origin.Y + tA[1, 0], Origin.Z + tA[2, 0],
                Origin.X + tA[0, 1], Origin.Y + tA[1, 1], Origin.Z + tA[2, 1] };
        }

        //Inserts a sketch segment for use when creating a Reference Axis
        private SketchSegment AddSketchGeometry(Axis axis, Origin origin)
        {
            if (ActiveSWModel.SketchManager.ActiveSketch == null)
            {
                ActiveSWModel.Extension.SelectByID2(
                    referenceSketchName, "SKETCH", 0, 0, 0, false, 0, null, 0);
                ActiveSWModel.SketchManager.Insert3DSketch(true);
            }

            //Insert sketch segment 0.1m long centered on the origin.
            SketchSegment rotAxis = ActiveSWModel.SketchManager.CreateLine(
                origin.X + 0.05 * axis.X,
                origin.Y + 0.05 * axis.Y,
                origin.Z + 0.05 * axis.Z,
                origin.X - 0.05 * axis.X,
                origin.Y - 0.05 * axis.Y,
                origin.Z - 0.05 * axis.Z);
            if (rotAxis == null)
            {
                ActiveSWModel.SketchManager.Insert3DSketch(true);
                return null;
            }
            rotAxis.ConstructionGeometry = true;
            rotAxis.Width = 2;

            //Close sketch
            if (ActiveSWModel.SketchManager.ActiveSketch != null)
            {
                ActiveSWModel.SketchManager.Insert3DSketch(true);
            }
            return rotAxis;
        }

        internal static string ResolveJointType(string requested, string inferred)
        {
            if (requested == "Automatically Detect") return inferred;
            if (requested == inferred ||
                ((requested == "continuous" || requested == "revolute") &&
                 (inferred == "continuous" || inferred == "revolute")))
                return requested;
            throw new InvalidOperationException($"Selected joint type {requested} conflicts with {inferred} motion.");
        }

        internal static string SingleMotion(int result, int r1, int r2, int l1, int l2)
        {
            if (result != 0 || r2 != 0 || l2 != 0) return null;
            if (r1 == 1 && l1 == 0) return "continuous";
            if (l1 == 1 && r1 == 0) return "prismatic";
            return null;
        }

        public bool EstimateGlobalJointFromComponents(Link parent, Link child)
        {
            var component = child.SWMainComponent;
            if (component == null) return false;
            var limits = new List<Mate2>();
            var joint = child.Joint;
            var pose = component.Transform2;
            if (pose == null) return false;
            using (var changes = new TemporaryAssemblyChanges())
            {
                changes.OnRestore(() => ActiveSWModel.ClearSelection2(true));
                foreach (var part in GetParentAncestorComponents(parent).Distinct())
                {
                    if (part.IsFixed()) continue;
                    changes.OnRestore(() => SetFixed(part, false));
                    SetFixed(part, true);
                }

                object[] mates = component.GetMates();
                foreach (Mate2 mate in (mates ?? new object[0]).OfType<Mate2>())
                {
                    if ((mate.Type != (int)swMateType_e.swMateANGLE &&
                         mate.Type != (int)swMateType_e.swMateDISTANCE) ||
                        mate.MinimumVariation == mate.MaximumVariation) continue;
                    Feature feature = (Feature)mate;
                    if (feature.IsSuppressed()) continue;
                    limits.Add(mate);
                    changes.OnRestore(() => SetSuppressed(feature, false));
                    SetSuppressed(feature, true);
                }

                int result = component.GetRemainingDOFs(
                    out int r1, out MathPoint point, out _, out MathVector rotation,
                    out int r2, out _, out _, out _,
                    out int l1, out MathVector translation, out int l2, out _);
                logger.Info($"{joint.Name}: DOF result={result}, rotation={r1}/{r2}, translation={l1}/{l2}");
                string motion = SingleMotion(result, r1, r2, l1, l2);
                if (motion == null) return false;
                var vector = motion == "continuous" ? rotation : translation;
                if (vector == null || (motion == "continuous" && point == null)) return false;
                joint.Type = motion;
                joint.Axis.SetXYZ(Axis.Normalize(vector.ArrayData, joint.Name));
                joint.Origin.SetXYZ(motion == "continuous" ? (double[])point.ArrayData : MathOps.GetXYZ(pose));
                joint.Origin.SetRPY(MathOps.GetRPY(pose));
                MoveOrigin(parent, child);
            }
            if (limits.Count > 0 && ComputeJointLimits && parent.SWMainComponent != null)
                AddLimits(joint, limits, parent.SWMainComponent, component);
            return true;
        }

        private void EstimateGlobalJointFromRefGeometry(Link child)
        {
            var joint = child.Joint;
            var transform = GetCoordinateSystemTransform(joint.CoordinateSystemName);
            joint.Origin.SetXYZ(MathOps.GetXYZ(transform));
            joint.Origin.SetRPY(MathOps.GetRPY(transform));
            if (joint.RequiresAxis)
            {
                bool rotational = joint.Type == "revolute" || joint.Type == "continuous";
                joint.Axis.SetXYZ(GetRefAxis(joint.AxisName, rotational ? joint.Origin.GetXYZ() : null,
                    offset => Pivots.Record(child, MathOps.GetTransformation(transform), offset)));
            }
        }

        // GetComponents(false) returns instances in the root assembly context, including
        // nested instances. Their Transform2 already includes ancestor transforms.
        private Feature ResolveReference(string reference, string type, out MathTransform placement)
        {
            var parts = GetComponentRefGeoNames(reference);
            string name = parts["geo"];
            placement = null;
            var assembly = (AssemblyDoc)ActiveSWModel;
            Feature feature;
            if (parts["component"].Length == 0)
            {
                feature = (Feature)assembly.FeatureByName(name);
            }
            else
            {
                object[] instances = assembly.GetComponents(false);
                var instance = instances?.Cast<Component2>().SingleOrDefault(c => c.Name2 == parts["component"]);
                if (instance == null || instance.IsSuppressed() || (placement = instance.Transform2) == null)
                    throw new InvalidOperationException("Cannot resolve component for " + reference);
                // The document's active configuration can differ from this instance's configuration.
                feature = instance.FeatureByName(name);
            }
            if (feature == null || feature.GetTypeName2() != type || feature.IsSuppressed())
                throw new InvalidOperationException("Cannot resolve " + type + " " + reference);
            return feature;
        }

        private MathTransform GetCoordinateSystemTransform(string reference)
        {
            Feature feature = ResolveReference(reference, "CoordSys", out MathTransform placement);
            var data = feature.GetDefinition() as CoordinateSystemFeatureData;
            MathTransform local = data?.Transform;
            if (local == null)
                throw new InvalidOperationException("Cannot resolve coordinate system " + reference);
            return placement == null ? local : local.Multiply(placement);
        }

        private void MoveOrigin(Link parent, Link nonLocalizedChild)
        {
            double xMax = Double.MinValue;
            double yMax = Double.MinValue;
            double zMax = Double.MinValue;
            double xMin = Double.MaxValue;
            double yMin = Double.MaxValue;
            double zMin = Double.MaxValue;
            double[] points;

            foreach (Component2 comp in nonLocalizedChild.SWComponents)
            {
                // Returns box as [ XCorner1, YCorner1, ZCorner1, XCorner2, YCorner2, ZCorner2 ]
                points = comp.GetBox(false, false);
                xMax = MathOps.Max(points[0], points[3], xMax);
                yMax = MathOps.Max(points[1], points[4], yMax);
                zMax = MathOps.Max(points[2], points[5], zMax);
                xMin = MathOps.Min(points[0], points[3], xMin);
                yMin = MathOps.Min(points[1], points[4], yMin);
                zMin = MathOps.Min(points[2], points[5], zMin);
            }
            string coordsys = parent.Joint.CoordinateSystemName;
            MathTransform parentTransform = GetCoordinateSystemTransform(coordsys);

            double[] xyzParent = MathOps.GetXYZ(parentTransform);
            double[] xyzJointAxis = nonLocalizedChild.Joint.Axis.GetXYZ();
            double[] xyzOrigin = nonLocalizedChild.Joint.Origin.GetXYZ();
            double[] idealOrigin =
                MathOps.ClosestPointOnLineToPoint(xyzParent, xyzJointAxis, xyzOrigin);

            nonLocalizedChild.Joint.Origin.SetXYZ(
                MathOps.ClosestPointOnLineWithinBox(xMin, xMax, yMin, yMax, zMin, zMax,
                    nonLocalizedChild.Joint.Axis.GetXYZ(), idealOrigin));
        }

        public double[] EstimateAxis(string axisName) => GetRefAxis(axisName, null);

        private double[] GetRefAxis(string axisStr, double[] origin, Action<double[]> recordOffset = null)
        {
            Feature feature = ResolveReference(axisStr, "RefAxis", out MathTransform placement);
            if (!(feature.GetSpecificFeature2() is RefAxis axis))
                throw new InvalidOperationException("Cannot resolve reference axis " + axisStr);
            return ReferenceDirection(axis.GetRefAxisParams(), placement == null
                ? DenseMatrix.CreateIdentity(4) : MathOps.GetTransformation(placement), origin, axisStr, recordOffset);
        }

        internal static double[] ReferenceDirection(double[] points, Matrix<double> assemblyFromPart,
            double[] origin, string name, Action<double[]> recordOffset = null)
        {
            if (points == null || points.Length != 6)
                throw new InvalidOperationException("Cannot read reference axis " + name);
            // Retain the historical start-minus-end convention for user-selected axes.
            var line = new DenseVector(new[] { points[0] - points[3], points[1] - points[4],
                points[2] - points[5], 0.0 });
            var direction = Axis.Normalize((assemblyFromPart * line).SubVector(0, 3).ToArray(), name);
            if (origin != null)
            {
                var point = assemblyFromPart * new DenseVector(new[] { points[0], points[1], points[2], 1.0 });
                var nearest = MathOps.ClosestPointOnLineToPoint(origin, direction, point.SubVector(0, 3).ToArray());
                double distance = Math.Sqrt(MathOps.Distance2(nearest, origin));
                const double toleranceMeters = 1e-5;
                if (double.IsNaN(distance) || double.IsInfinity(distance))
                    throw new InvalidOperationException("Invalid pivot or reference axis " + name);
                if (distance > toleranceMeters)
                {
                    if (recordOffset == null)
                        throw new InvalidOperationException($"Joint origin is {distance:G5} m off axis {name}. " +
                            "Select a coordinate system on the axis (tolerance 0.01 mm).");
                    recordOffset(nearest.Zip(origin, (a, b) => a - b).ToArray());
                }
            }
            return direction;
        }

        public double[] LocalizeAxis(double[] axis, string coordsys)
        {
            return LocalizeAxis(axis, GetCoordinateSystemTransform(coordsys));
        }

        private static double[] LocalizeAxis(double[] axis, MathTransform coordsysTransform)
        {
            return LocalDirection(axis, MathOps.GetTransformation(coordsysTransform));
        }

        internal static double[] LocalDirection(double[] axis, Matrix<double> assemblyFromJoint)
        {
            var rotation = assemblyFromJoint.SubMatrix(0, 3, 0, 3);
            var local = rotation.Transpose() * new DenseVector(axis);
            return Axis.Normalize(local.ToArray(), "joint");
        }

        // Creates a list of all the features of this type.
        private Dictionary<string, List<Feature>> GetFeaturesOfType(string featureName, bool topLevelOnly)
        {
            Dictionary<string, List<Feature>> features = new Dictionary<string, List<Feature>>();
            GetFeaturesOfType(ActiveSWModel, featureName, topLevelOnly, "", features);
            return features;
        }

        private void GetFeaturesOfType(ModelDoc2 modelDoc, string featureName,
            bool topLevelOnly, string keyName, Dictionary<string, List<Feature>> features)
        {
            string fileName = (string.IsNullOrWhiteSpace(keyName)) ? modelDoc.GetTitle() : keyName;
            logger.Info("Retrieving features of type [" + featureName + "] from " + fileName);

            features[keyName] = new List<Feature>();

            object[] featureObjects = modelDoc.FeatureManager.GetFeatures(false);
            if (featureObjects == null)
            {
                logger.Info("No features found in " + modelDoc.GetTitle());
                return;
            }

            logger.Info("Found " + featureObjects.Length + " in " + fileName);
            foreach (Feature feat in featureObjects)
            {
                if (feat.GetTypeName2() == featureName)
                {
                    features[keyName].Add(feat);
                }
            }

            logger.Info("Found " + features[keyName].Count + " features of type [" + featureName + "] in " + fileName);
            if (!topLevelOnly && modelDoc.GetType() == (int)swDocumentTypes_e.swDocASSEMBLY)
            {
                logger.Info("Proceeding through assembly components");
                AssemblyDoc assyDoc = (AssemblyDoc)modelDoc;

                object[] components = assyDoc.GetComponents(false);

                // If there are no components in an assembly, this object will be null.
                if (components != null)
                {
                    logger.Info(components.Length + " components to check");
                    foreach (Component2 comp in components)
                    {
                        ModelDoc2 doc = comp.GetModelDoc2();
                        if (doc != null)
                        {
                            //We already have all the components in an assembly, we don't want
                            // to recur as we go through them. (topLevelOnly = true)
                            GetFeaturesOfType(doc, featureName, true, comp.Name2, features);
                        }
                    }
                }
            }
        }

        internal static Dictionary<string, string> GetComponentRefGeoNames(string reference)
        {
            if (string.IsNullOrWhiteSpace(reference))
                throw new InvalidOperationException("Missing reference geometry name.");
            int suffix = reference.LastIndexOf(" <", StringComparison.Ordinal);
            bool qualified = suffix > 0 && reference.EndsWith(">", StringComparison.Ordinal);
            return new Dictionary<string, string>
            {
                ["geo"] = qualified ? reference.Substring(0, suffix).TrimEnd() : reference,
                ["component"] = qualified ? reference.Substring(suffix + 2, reference.Length - suffix - 3) : ""
            };
        }

        private List<string> FindRefGeoNames(string FeatureName)
        {
            Dictionary<string, List<Feature>> features = GetFeaturesOfType(FeatureName, false);
            List<string> featureNames = new List<string>();
            foreach (string key in features.Keys)
            {
                foreach (Feature feat in features[key])
                {
                    if (String.IsNullOrWhiteSpace(key))
                    {
                        featureNames.Add(feat.Name);
                    }
                    else
                    {
                        featureNames.Add(feat.Name + " <" + key + ">");
                    }
                }
            }
            return featureNames;
        }

        public void UpdateReferenceGeometries()
        {
            List<string> coordinateSystemNames = FindRefGeoNames("CoordSys");
            List<string> axesNames = FindRefGeoNames("RefAxis");

            ReferenceCoordinateSystemNames.Clear();
            ReferenceCoordinateSystemNames.AddRange(coordinateSystemNames);

            ReferenceAxesNames.Clear();
            ReferenceAxesNames.AddRange(axesNames);
        }

        public List<string> GetRefCoordinateSystems()
        {
            return new List<string>(ReferenceCoordinateSystemNames);
        }

        public List<string> GetRefAxes()
        {
            return new List<string>(ReferenceAxesNames);
        }

        //This method adds in the limits from a limit mate, to make a joint a revolute joint.
        // It really needs to checked for correctness.
        private static void AddLimits(Joint Joint, List<Mate2> limitMates,
            Component2 parentComponent, Component2 childComponent)
        {
            logger.Info("Parent SW Component: " + parentComponent.Name2);
            logger.Info("Child SW Component: " + childComponent.Name2);
            // The number of limit Mates should only be one. But for completeness, I cycle through
            // every found limit mate.
            foreach (Mate2 swMate in limitMates)
            {
                logger.Info("Determining limit mate eligibility ");
                List<Component2> entities = new List<Component2>();
                for (int i = 0; i < swMate.GetMateEntityCount(); i++)
                {
                    MateEntity2 entity = swMate.MateEntity(i);
                    
                    // Check if entity.ReferenceComponent is null and skip if so
                    if (entity.ReferenceComponent == null)
                    {
                        logger.Warn("Mate entity has no reference component");
                        continue;
                    }
                    
                    entities.Add(entity.ReferenceComponent);
                    logger.Info("Adding component entity: " + entity.ReferenceComponent.Name2);

                    Component2 parent = entity.ReferenceComponent.GetParent();
                    while (parent != null)
                    {
                        logger.Info("Adding component entity: " + parent.Name2);
                        entities.Add(parent);
                        parent = parent.GetParent();
                    }
                }

                if (entities.Contains(parentComponent) && entities.Contains(childComponent))
                {
                    // [TODO] This assumes the limit mate limits the right degree of freedom,
                    // it really should check that assumption
                    if ((Joint.Type == "continuous" && swMate.Type ==
                            (int)swMateType_e.swMateANGLE) ||
                        (Joint.Type == "prismatic" && swMate.Type ==
                            (int)swMateType_e.swMateDISTANCE))
                    {
                        // Unclear if flipped is the right thing we want to be checking here.
                        // From a sample size of 1, in SolidWorks it appears that an aligned and
                        // anti-aligned mates are NOT flipped...
                        if (!swMate.Flipped)
                        {
                            // Reverse mate directions, for some reason
                            Joint.Limit.Upper = -swMate.MinimumVariation;
                            Joint.Limit.Lower = -swMate.MaximumVariation;
                        }
                        else
                        {
                            // Lucky me that no conversion is necessary
                            Joint.Limit.Upper = swMate.MaximumVariation;
                            Joint.Limit.Lower = swMate.MinimumVariation;
                        }
                        if (Joint.AxisReversed) Joint.Limit.ReverseDirection();
                        if (Joint.Type == "continuous")
                        {
                            Joint.Type = "revolute";
                        }
                    }
                }
            }
        }

        private static void SetSuppressed(Feature feature, bool suppressed)
        {
            if (feature.IsSuppressed() == suppressed) return;
            var action = suppressed ? swFeatureSuppressionAction_e.swSuppressFeature :
                swFeatureSuppressionAction_e.swUnSuppressFeature;
            if (!feature.SetSuppression2((int)action, (int)swInConfigurationOpts_e.swThisConfiguration, null))
                throw new InvalidOperationException("Could not update suppression of " + feature.Name);
        }

        private void SetFixed(Component2 part, bool fixedState)
        {
            if (part.IsFixed() == fixedState) return;
            ActiveSWModel.ClearSelection2(true);
            if (!part.Select4(false, null, false))
                throw new InvalidOperationException("Could not select " + part.Name2);
            var assembly = (AssemblyDoc)ActiveSWModel;
            if (fixedState) assembly.FixComponent();
            else assembly.UnfixComponent();
            if (part.IsFixed() != fixedState)
                throw new InvalidOperationException("Could not update fixed state of " + part.Name2);
        }

        private List<Component2> GetParentAncestorComponents(Link node)
        {
            List<Component2> components = new List<Component2>(node.SWComponents);
            if (node.Parent != null)
            {
                components.AddRange(GetParentAncestorComponents(node.Parent));
            }
            return components;
        }

        #endregion Joint methods
    }

    public enum MeshExportFormat
    {
        STL,
        THREEDXML
    }
}