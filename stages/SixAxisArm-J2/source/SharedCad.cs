using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class ArmLayout
{
    public LinkSpec[] Links { get; set; }
    public JointSpec[] Joints { get; set; }
    public double[][] Fingers { get; set; }
}

public class LinkSpec
{
    public string Name { get; set; }
    public double[] Origin { get; set; }
    public double[] Color { get; set; }
    public double Density { get; set; }
    public ShapeSpec[] Shapes { get; set; }
}

public class ShapeSpec
{
    public string Name { get; set; }
    public string Kind { get; set; }
    public double[] Center { get; set; }
    public double[] Size { get; set; }
    public int Axis { get; set; }
    public double Radius { get; set; }
    public HoleSpec[] Holes { get; set; }
}

public class HoleSpec
{
    public double[] Center { get; set; }
    public double Radius { get; set; }
}

public class JointSpec
{
    public string Name { get; set; }
    public string Parent { get; set; }
    public string Child { get; set; }
}

public class CadMass
{
    public string Name { get; set; }
    public double VolumeM3 { get; set; }
    public double MassKg { get; set; }
    public double[] CenterM { get; set; }
    public double[] InertiaKgM2 { get; set; }
}

public partial class ArmCadBuilder
{
    private const double GeometryTolerance = 1e-7;
    private readonly ISldWorks app;
    private readonly IMathUtility math;
    private readonly List<string> ownedDocuments = new List<string>();
    private readonly Dictionary<string, IModelDoc2> parts = new Dictionary<string, IModelDoc2>();
    private readonly Dictionary<string, LinkSpec> specs = new Dictionary<string, LinkSpec>();
    private readonly Dictionary<string, IComponent2> components = new Dictionary<string, IComponent2>();
    private readonly List<CadMass> massProperties = new List<CadMass>();

    private ArmCadBuilder(ISldWorks app)
    {
        this.app = app;
        math = (IMathUtility)app.GetMathUtility();
    }

    public static void Build(string root, string templates)
    {
        WithApplication(builder => builder.Generate(root, templates));
    }

    public static void Reopen(string root)
    {
        WithApplication(builder => builder.ReopenAssembly(root));
    }

    private static void WithApplication(Action<ArmCadBuilder> action)
    {
        var existingIds = new List<int>();
        foreach (var process in Process.GetProcessesByName("SLDWORKS"))
            existingIds.Add(process.Id);

        ISldWorks app;
        try
        {
            app = (ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
        }
        catch (COMException)
        {
            app = (ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        }

        var builder = new ArmCadBuilder(app);
        int processId = app.GetProcessID();
        bool startedForBuild = !existingIds.Contains(processId);
        try
        {
            action(builder);
        }
        finally
        {
            try
            {
                builder.CloseDocuments();
                if (startedForBuild && app.GetDocumentCount() == 0)
                    app.ExitApp();
            }
            catch (COMException error)
            {
                // Some headless sessions exit as soon as their last document is closed.
                if (!startedForBuild || error.ErrorCode != unchecked((int)0x80010108))
                    throw;
            }
        }
    }

    private void Generate(string root, string templates)
    {
        var json = new JavaScriptSerializer();
        var layout = json.Deserialize<ArmLayout>(File.ReadAllText(Path.Combine(root, "arm-layout.json")));
        string cadFolder = Path.Combine(root, "cad");
        string assemblyPath = Path.Combine(cadFolder, "SixAxisArm.SLDASM");
        EnsureNotOpen(assemblyPath);
        foreach (var link in layout.Links)
            EnsureNotOpen(Path.Combine(cadFolder, link.Name + ".SLDPRT"));

        foreach (var link in layout.Links)
        {
            specs.Add(link.Name, link);
            IModelDoc2 model = NewDocument(Path.Combine(templates, "gb_part.prtdot"));
            foreach (var shape in link.Shapes)
                Extrude(model, shape);
            model.MaterialPropertyValues = new double[] {
                link.Color[0], link.Color[1], link.Color[2], 0.3, 0.8, 0.45, 0.45, 0.0, 0.0
            };
            model.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
            model.ViewZoomtofit2();
            RecordMass(model, link);
            Save(model, Path.Combine(cadFolder, link.Name + ".SLDPRT"));
            parts.Add(link.Name, model);
            Console.WriteLine("Part " + link.Name + " saved");
        }

        IModelDoc2 assemblyModel = NewDocument(Path.Combine(templates, "gb_assembly.asmdot"));
        var assembly = (IAssemblyDoc)assemblyModel;
        foreach (var link in layout.Links)
        {
            if (link.Name != "Finger")
                components.Add(link.Name, Insert(assembly, parts[link.Name], link.Origin));
        }

        foreach (var joint in layout.Joints)
        {
            var child = components[joint.Child];
            if (child.IsFixed())
            {
                assemblyModel.ClearSelection2(true);
                child.Select4(false, null, false);
                assembly.UnfixComponent();
            }
            AddRevolute(assemblyModel, assembly, joint);
        }

        foreach (var offset in layout.Fingers)
        {
            double[] origin = specs["ToolCarrier"].Origin;
            var finger = Insert(assembly, parts["Finger"], new double[] {
                origin[0] + offset[0], origin[1] + offset[1], origin[2] + offset[2]
            });
            AddFingerMate(assemblyModel, assembly, finger);
        }

        assemblyModel.ClearSelection2(true);
        assemblyModel.ForceRebuild3(false);
        VerifyAssembly(assembly, layout);
        SetDesktopView(assemblyModel);
        Save(assemblyModel, assemblyPath);
        File.WriteAllText(Path.Combine(cadFolder, "mass-properties.json"), json.Serialize(massProperties));
    }

    private void ReopenAssembly(string root)
    {
        var json = new JavaScriptSerializer();
        var layout = json.Deserialize<ArmLayout>(File.ReadAllText(Path.Combine(root, "arm-layout.json")));
        string assemblyPath = Path.Combine(root, "cad", "SixAxisArm.SLDASM");
        var openModel = app.GetOpenDocumentByName(assemblyPath) as IModelDoc2;
        int errors = 0;
        int warnings = 0;
        var reopened = openModel ?? (IModelDoc2)app.OpenDoc6(assemblyPath, (int)swDocumentTypes_e.swDocASSEMBLY,
            (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errors, ref warnings);
        if (reopened == null || errors != 0)
            throw new InvalidOperationException("Assembly could not be reopened. Error " + errors);
        if (openModel == null)
            ownedDocuments.Add(reopened.GetTitle());
        VerifyAssembly((IAssemblyDoc)reopened, layout);
        Console.WriteLine((openModel == null ? "Reopened and verified " : "Verified open assembly ") + assemblyPath);
    }

    private void SetDesktopView(IModelDoc2 model)
    {
        var view = (IModelView)model.ActiveView;
        double right = 1.0 / Math.Sqrt(2.0);
        double up = 1.0 / Math.Sqrt(6.0);
        double forward = 1.0 / Math.Sqrt(3.0);
        // Camera looks from (1, -1, 1), with model Z pointing up on screen.
        view.Orientation3 = (MathTransform)math.CreateTransform(new double[] {
            right, -up, forward,
            right, up, -forward,
            0, 2 * up, forward,
            0, 0, 0, 1, 0, 0, 0
        });
        model.ViewZoomtofit2();
        model.NameView("Desktop Z Up");
    }

    private void EnsureNotOpen(string path)
    {
        if (app.GetOpenDocumentByName(path) != null)
            throw new InvalidOperationException("Close the generated document before rebuilding: " + path);
    }

    private IModelDoc2 NewDocument(string template)
    {
        var model = (IModelDoc2)app.NewDocument(template, 0, 0.0, 0.0);
        if (model == null)
            throw new InvalidOperationException("NewDocument failed: " + template);
        ownedDocuments.Add(model.GetTitle());
        return model;
    }

    private void CloseDocuments()
    {
        for (int index = ownedDocuments.Count - 1; index >= 0; index--)
            app.CloseDoc(ownedDocuments[index]);
        ownedDocuments.Clear();
    }

    private void Extrude(IModelDoc2 model, ShapeSpec shape)
    {
        bool isBox = shape.Kind == "Box" || shape.Kind == "RoundRect";
        int axis = shape.Kind == "Box" ? 2 : shape.Axis;
        model.ClearSelection2(true);
        IFeature plane = FindPlane(model, axis);
        if (!plane.Select2(false, 0))
            throw new InvalidOperationException("Could not select a sketch plane for " + shape.Name);

        ISketchManager sketch = model.SketchManager;
        sketch.InsertSketch(false);
        var active = (ISketch)sketch.ActiveSketch;
        if (active == null)
            throw new InvalidOperationException("No active sketch for " + shape.Name);
        var transform = active.ModelToSketchTransform;
        double[] center = SketchPoint(shape.Center, transform);
        double depth = isBox ? shape.Size[axis] : shape.Size[1];
        sketch.AddToDB = true;
        if (isBox)
        {
            double[] a = SketchPoint(new double[] {
                shape.Center[0] - shape.Size[0] / 2, shape.Center[1] - shape.Size[1] / 2, shape.Center[2] - shape.Size[2] / 2
            }, transform);
            double[] b = SketchPoint(new double[] {
                shape.Center[0] + shape.Size[0] / 2, shape.Center[1] + shape.Size[1] / 2, shape.Center[2] + shape.Size[2] / 2
            }, transform);
            if (shape.Kind == "RoundRect" && shape.Radius > 0)
                DrawRoundedRectangle(sketch, a, b, shape.Radius);
            else
                sketch.CreateCornerRectangle(a[0], a[1], 0, b[0], b[1], 0);
        }
        else if (shape.Kind == "Hex")
        {
            for (int side = 0; side < 6; side++)
            {
                double startAngle = side * Math.PI / 3;
                double endAngle = startAngle + Math.PI / 3;
                sketch.CreateLine(center[0] + shape.Size[0]*Math.Cos(startAngle),
                    center[1] + shape.Size[0]*Math.Sin(startAngle), 0,
                    center[0] + shape.Size[0]*Math.Cos(endAngle),
                    center[1] + shape.Size[0]*Math.Sin(endAngle), 0);
            }
        }
        else
        {
            sketch.CreateCircleByRadius(center[0], center[1], 0.0, shape.Size[0]);
            if (shape.Kind == "Tube")
                sketch.CreateCircleByRadius(center[0], center[1], 0.0, shape.Size[2]);
        }
        if (shape.Holes != null)
        {
            foreach (var hole in shape.Holes)
            {
                double[] holeCenter = SketchPoint(hole.Center, transform);
                sketch.CreateCircleByRadius(holeCenter[0], holeCenter[1], 0.0, hole.Radius);
            }
        }
        sketch.AddToDB = false;

        double start = center[2] - depth / 2;
        int startType = Math.Abs(start) > GeometryTolerance ? (int)swStartConditions_e.swStartOffset : 0;
        IFeature feature = model.FeatureManager.FeatureExtrusion2(
            true, false, false, 0, 0, depth, depth,
            false, false, false, false, 0.0, 0.0, false, false, false, false,
            true, true, true, startType, Math.Abs(start), start < 0.0);
        if (feature == null)
            throw new InvalidOperationException("Could not create " + shape.Name);
        feature.Name = shape.Name;
    }

    private static void DrawRoundedRectangle(ISketchManager sketch, double[] a, double[] b, double radius)
    {
        double xmin = Math.Min(a[0], b[0]);
        double xmax = Math.Max(a[0], b[0]);
        double ymin = Math.Min(a[1], b[1]);
        double ymax = Math.Max(a[1], b[1]);
        if (radius >= Math.Min(xmax-xmin, ymax-ymin) / 2)
            throw new InvalidOperationException("Corner radius must fit inside the rounded profile.");
        sketch.CreateLine(xmin+radius, ymin, 0, xmax-radius, ymin, 0);
        DrawQuarterArc(sketch, xmax-radius, ymin+radius, xmax-radius, ymin, xmax, ymin+radius);
        sketch.CreateLine(xmax, ymin+radius, 0, xmax, ymax-radius, 0);
        DrawQuarterArc(sketch, xmax-radius, ymax-radius, xmax, ymax-radius, xmax-radius, ymax);
        sketch.CreateLine(xmax-radius, ymax, 0, xmin+radius, ymax, 0);
        DrawQuarterArc(sketch, xmin+radius, ymax-radius, xmin+radius, ymax, xmin, ymax-radius);
        sketch.CreateLine(xmin, ymax-radius, 0, xmin, ymin+radius, 0);
        DrawQuarterArc(sketch, xmin+radius, ymin+radius, xmin, ymin+radius, xmin+radius, ymin);
    }

    private static void DrawQuarterArc(ISketchManager sketch, double cx, double cy,
        double ax, double ay, double bx, double by)
    {
        double mx = cx + (ax+bx-2*cx)/Math.Sqrt(2.0);
        double my = cy + (ay+by-2*cy)/Math.Sqrt(2.0);
        if (sketch.Create3PointArc(ax, ay, 0, bx, by, 0, mx, my, 0) == null)
            throw new InvalidOperationException("Could not create rounded corner arc.");
    }

    private static IFeature FindPlane(IModelDoc2 model, int axis)
    {
        for (IFeature feature = (IFeature)model.FirstFeature(); feature != null; feature = (IFeature)feature.GetNextFeature())
        {
            if (feature.GetTypeName2() != "RefPlane")
                continue;
            var plane = (IRefPlane)feature.GetSpecificFeature2();
            double[] transform = (double[])plane.Transform.ArrayData;
            if (Math.Abs(transform[6 + axis]) > 0.99)
                return feature;
        }
        throw new InvalidOperationException("Could not find perpendicular reference plane.");
    }

    private double[] SketchPoint(double[] point, MathTransform transform)
    {
        var mathPoint = (IMathPoint)math.CreatePoint(point);
        return (double[])mathPoint.IMultiplyTransform(transform).ArrayData;
    }

    private void Save(IModelDoc2 model, string path)
    {
        int ownedIndex = ownedDocuments.IndexOf(model.GetTitle());
        model.ClearSelection2(true);
        int errors = 0;
        int warnings = 0;
        bool saved = model.Extension.SaveAs(path, 0, (int)swSaveAsOptions_e.swSaveAsOptions_Silent,
            null, ref errors, ref warnings);
        if (!saved || errors != 0)
            throw new InvalidOperationException("Save failed for " + path + ". Error " + errors);
        if (ownedIndex >= 0)
            ownedDocuments[ownedIndex] = model.GetTitle();
    }

    private void RecordMass(IModelDoc2 model, LinkSpec link)
    {
        object[] bodies = ((IPartDoc)model).GetBodies2((int)swBodyType_e.swSolidBody, true) as object[];
        if (bodies == null || bodies.Length != 1)
            throw new InvalidOperationException(link.Name + " must contain exactly one solid body.");
        IMassProperty property = model.Extension.CreateMassProperty();
        double[] inertia = (double[])property.GetMomentOfInertia((int)swMassPropertyMoment_e.swMassPropertyMomentAboutCenterOfMass);
        double ratio = link.Density / property.Density;
        if (property.Volume <= 0.0 || double.IsNaN(ratio) || double.IsInfinity(ratio))
            throw new InvalidOperationException("Invalid mass properties for " + link.Name);
        for (int index = 0; index < inertia.Length; index++)
            inertia[index] *= ratio;
        massProperties.Add(new CadMass {
            Name = link.Name,
            VolumeM3 = property.Volume,
            MassKg = property.Volume * link.Density,
            CenterM = (double[])property.CenterOfMass,
            InertiaKgM2 = inertia
        });
    }

    private IComponent2 Insert(IAssemblyDoc assembly, IModelDoc2 part, double[] origin)
    {
        IComponent2 component = assembly.AddComponent5(part.GetPathName(), 0, "", false, "", 0, 0, 0);
        if (component == null)
            throw new InvalidOperationException("Failed to add " + part.GetTitle());
        var transform = (MathTransform)math.CreateTransform(new double[] {
            1, 0, 0, 0, 1, 0, 0, 0, 1, origin[0], origin[1], origin[2], 1, 0, 0, 0
        });
        component.Transform2 = transform;
        return component;
    }

    private void AddRevolute(IModelDoc2 model, IAssemblyDoc assembly, JointSpec joint)
    {
        string prefix = joint.Name.Substring(0, 2);
        ShapeSpec pilot = Array.Find(specs[joint.Parent].Shapes, shape => shape.Name == prefix + "_Pilot");
        ShapeSpec bearing = Array.Find(specs[joint.Child].Shapes, shape => shape.Name == prefix + "_Bearing");
        IFace2 parentCylinder = FindCylinder(parts[joint.Parent], pilot);
        IFace2 childCylinder = FindCylinder(parts[joint.Child], bearing);
        IFace2 parentSeat = FindSeat(parts[joint.Parent], parentCylinder, pilot, 1);
        IFace2 childSeat = FindSeat(parts[joint.Child], childCylinder, bearing, -1);
        AddMate(model, assembly, joint, parentCylinder, childCylinder, swMateType_e.swMateCONCENTRIC);
        AddMate(model, assembly, joint, parentSeat, childSeat, swMateType_e.swMateCOINCIDENT);
        Console.WriteLine("Revolute " + joint.Name + " mated");
    }

    private static IFace2 FindCylinder(IModelDoc2 model, ShapeSpec shape)
    {
        object[] bodies = (object[])((IPartDoc)model).GetBodies2((int)swBodyType_e.swSolidBody, true);
        foreach (IBody2 body in bodies)
        {
            foreach (IFace2 face in (object[])body.GetFaces())
            {
                var surface = (ISurface)face.GetSurface();
                if (!surface.IsCylinder())
                    continue;
                double[] parameters = (double[])surface.CylinderParams;
                if (Math.Abs(parameters[6] - shape.Size[0]) > GeometryTolerance ||
                    Math.Abs(parameters[3 + shape.Axis]) < 0.99)
                    continue;
                bool matches = true;
                for (int axis = 0; axis < 3; axis++)
                {
                    if (axis != shape.Axis && Math.Abs(parameters[axis] - shape.Center[axis]) > GeometryTolerance)
                        matches = false;
                }
                if (matches)
                    return face;
            }
        }
        throw new InvalidOperationException("Cylinder location not found for " + shape.Name);
    }

    private static IFace2 FindSeat(IModelDoc2 model, IFace2 cylinder, ShapeSpec shape, int direction)
    {
        int axis = shape.Axis;
        double coordinate = shape.Center[axis] + direction * shape.Size[1] / 2;
        foreach (IEdge edge in (object[])cylinder.GetEdges())
        {
            foreach (IFace2 face in (object[])edge.GetTwoAdjacentFaces2())
            {
                if (face == null || !((ISurface)face.GetSurface()).IsPlane())
                    continue;
                double[] bounds = (double[])face.GetBox();
                if (Math.Abs(bounds[axis] - coordinate) < GeometryTolerance &&
                    Math.Abs(bounds[axis + 3] - coordinate) < GeometryTolerance)
                    return face;
            }
        }
        // Merged details can split a cylindrical surface into separate axial bands.
        foreach (IBody2 body in (object[])((IPartDoc)model).GetBodies2((int)swBodyType_e.swSolidBody, true))
        {
            foreach (IFace2 face in (object[])body.GetFaces())
            {
                if (!((ISurface)face.GetSurface()).IsPlane())
                    continue;
                double[] bounds = (double[])face.GetBox();
                if (Math.Abs(bounds[axis]-coordinate) < GeometryTolerance &&
                    Math.Abs(bounds[axis+3]-coordinate) < GeometryTolerance)
                    return face;
            }
        }
        throw new InvalidOperationException("Axial seating face not found for " + shape.Name);
    }

    private void AddMate(IModelDoc2 model, IAssemblyDoc assembly, JointSpec joint,
        IFace2 parent, IFace2 child, swMateType_e type)
    {
        model.ClearSelection2(true);
        var parentEntity = (IEntity)components[joint.Parent].GetCorrespondingEntity(parent);
        var childEntity = (IEntity)components[joint.Child].GetCorrespondingEntity(child);
        if (parentEntity == null || childEntity == null ||
            !parentEntity.Select4(false, null) || !childEntity.Select4(true, null))
            throw new InvalidOperationException("Cannot select mating faces for " + joint.Name);
        int error = 0;
        var mate = assembly.AddMate5((int)type, (int)swMateAlign_e.swMateAlignCLOSEST, false,
            0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out error);
        if (mate == null || error != (int)swAddMateError_e.swAddMateError_NoError)
            throw new InvalidOperationException(joint.Name + " " + type + " failed with code " + error);
        ((IFeature)mate).Name = joint.Name + "_" + (type == swMateType_e.swMateCONCENTRIC ? "Axis" : "Seat");
    }

    private void AddFingerMate(IModelDoc2 model, IAssemblyDoc assembly, IComponent2 finger)
    {
        model.ClearSelection2(true);
        if (!components["ToolCarrier"].Select4(false, null, false) || !finger.Select4(true, null, false))
            throw new InvalidOperationException("Cannot select the finger and its carrier.");
        int error;
        var mate = assembly.AddMate5((int)swMateType_e.swMateLOCK, (int)swMateAlign_e.swMateAlignCLOSEST, false,
            0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out error);
        if (mate == null || error != (int)swAddMateError_e.swAddMateError_NoError)
            throw new InvalidOperationException("Cannot attach finger to its carrier. Code " + error);
    }

    private static void VerifyAssembly(IAssemblyDoc assembly, ArmLayout layout)
    {
        var members = (object[])assembly.GetComponents(true);
        if (members == null || members.Length != layout.Links.Length - 1 + layout.Fingers.Length)
            throw new InvalidOperationException("The assembly has an unexpected component count.");
        foreach (IComponent2 component in members)
        {
            string name = Path.GetFileNameWithoutExtension(component.GetPathName());
            if (component.GetModelDoc2() == null)
                throw new InvalidOperationException("Unresolved part " + name);
            double[] transform = (double[])component.Transform2.ArrayData;
            object[] mates = component.GetMates() as object[];
            if (name == "Finger")
            {
                if (component.IsFixed() || mates == null || mates.Length != 1 || ((IMate2)mates[0]).Type != (int)swMateType_e.swMateLOCK)
                    throw new InvalidOperationException("A finger does not follow the carrier.");
                continue;
            }
            if (component.IsFixed() != (name == "Base"))
                throw new InvalidOperationException("Unexpected fixed state for " + name);
            LinkSpec link = Array.Find(layout.Links, item => item.Name == name);
            for (int index = 0; index < 9; index++)
            {
                if (Math.Abs(transform[index] - (index % 4 == 0 ? 1.0 : 0.0)) > 0.0001)
                    throw new InvalidOperationException("Unexpected neutral orientation for " + name);
            }
            for (int axis = 0; axis < 3; axis++)
            {
                if (Math.Abs(transform[9 + axis] - link.Origin[axis]) > 0.0001)
                    throw new InvalidOperationException("Mates moved " + name + " away from its required neutral pose.");
            }
            if (mates == null || mates.Length < 2)
                throw new InvalidOperationException(name + " is missing joint mates.");
        }
        Console.WriteLine("Verified " + members.Length + " resolved components and all neutral origins.");
    }

    protected static string ResolveRepoPath(string root, string p)
    {
        if (string.IsNullOrEmpty(p) || Path.IsPathRooted(p))
            return p;
        string repoRoot = Path.GetFullPath(Path.Combine(root, "..", ".."));
        return Path.GetFullPath(Path.Combine(repoRoot, p.Replace('/', Path.DirectorySeparatorChar)));
    }

    protected static void ResolveFilesMap(string root, Dictionary<string, string> files)
    {
        if (files == null) return;
        foreach (string key in new List<string>(files.Keys))
            files[key] = ResolveRepoPath(root, files[key]);
    }
}
