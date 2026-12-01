using System;
using System.Collections.Generic;
using System.IO;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class DetailedArmLayout : ArmLayout
{
    public LinkSpec[] HardwareParts { get; set; }
    public DetailPlacement[] Placements { get; set; }
}

public class DetailPlacement
{
    public string Name { get; set; }
    public string Part { get; set; }
    public string Parent { get; set; }
    public double[] Position { get; set; }
    public double[] Rotation { get; set; }
    public string Role { get; set; }
}

public class DetailInstance
{
    public string Name { get; set; }
    public string Part { get; set; }
    public string Group { get; set; }
    public double[] Transform { get; set; }
}

public partial class ArmCadBuilder
{
    private const string DetailedAssembly = "SixAxisArm_Detailed.SLDASM";
    private readonly Dictionary<string, DetailInstance> placed = new Dictionary<string, DetailInstance>();

    public static void BuildDetail(string root, string templates, bool reuseParts)
    {
        WithApplication(builder => builder.GenerateDetail(Path.Combine(root, "detail"), templates, reuseParts));
    }

    public static void VerifyDetail(string root)
    {
        WithApplication(builder => builder.ReopenDetail(Path.Combine(root, "detail")));
    }

    private static DetailedArmLayout ReadDetail(string folder)
    {
        return new JavaScriptSerializer().Deserialize<DetailedArmLayout>(
            File.ReadAllText(Path.Combine(folder, "detail-layout.json")));
    }

    private void GenerateDetail(string folder, string templates, bool reuseParts)
    {
        DetailedArmLayout layout = ReadDetail(folder);
        string native = Path.Combine(folder, "native");
        string meshes = Path.Combine(folder, "meshes");
        Directory.CreateDirectory(native);
        Directory.CreateDirectory(meshes);
        string assemblyPath = Path.Combine(native, DetailedAssembly);
        EnsureNotOpen(assemblyPath);

        var designParts = new List<LinkSpec>(layout.Links);
        designParts.AddRange(layout.HardwareParts);
        foreach (var part in designParts)
            EnsureNotOpen(Path.Combine(native, "D_" + part.Name + ".SLDPRT"));
        foreach (var part in designParts)
        {
            specs.Add(part.Name, part);
            string partPath = Path.Combine(native, "D_" + part.Name + ".SLDPRT");
            string meshPath = Path.Combine(meshes, part.Name + ".stl");
            if (reuseParts && File.Exists(partPath) && File.Exists(meshPath))
            {
                int errors = 0;
                int warnings = 0;
                IModelDoc2 existing = app.OpenDoc6(partPath, (int)swDocumentTypes_e.swDocPART,
                    (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errors, ref warnings);
                if (existing == null || errors != 0)
                    throw new InvalidOperationException("Could not reuse " + part.Name + ": " + errors);
                ownedDocuments.Add(existing.GetTitle());
                RecordMass(existing, part);
                parts.Add(part.Name, existing);
                continue;
            }
            IModelDoc2 model = NewDocument(Path.Combine(templates, "gb_part.prtdot"));
            foreach (var shape in part.Shapes)
            {
                try { Extrude(model, shape); }
                catch (Exception error)
                {
                    throw new InvalidOperationException(part.Name + " / " + shape.Name + ": " + error.Message, error);
                }
            }
            model.MaterialPropertyValues = new double[] {
                part.Color[0], part.Color[1], part.Color[2], 0.3, 0.8, 0.56, 0.65, 0.0, 0.0
            };
            model.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
            model.ViewZoomtofit2();
            model.GraphicsRedraw2();
            RecordMass(model, part);
            Save(model, partPath);
            WriteTessellation((IPartDoc)model, meshPath);
            parts.Add(part.Name, model);
            Console.WriteLine("Detailed part saved: " + part.Name);
        }

        IModelDoc2 doc = NewDocument(Path.Combine(templates, "gb_assembly.asmdot"));
        var assembly = (IAssemblyDoc)doc;
        foreach (var link in layout.Links)
        {
            IComponent2 component = Insert(assembly, parts[link.Name], link.Origin);
            components.Add(link.Name, component);
            placed.Add(link.Name, new DetailInstance {
                Name = link.Name, Part = link.Name, Group = link.Name,
                Transform = (double[])component.Transform2.ArrayData
            });
        }
        foreach (var joint in layout.Joints)
        {
            var child = components[joint.Child];
            if (child.IsFixed())
            {
                doc.ClearSelection2(true);
                child.Select4(false, null, false);
                assembly.UnfixComponent();
            }
            AddRevolute(doc, assembly, joint);
        }

        foreach (var item in layout.Placements)
        {
            double[] transform = Compose(placed[item.Parent].Transform, item.Rotation, item.Position);
            var origin = new double[] {transform[9], transform[10], transform[11]};
            IComponent2 component = Insert(assembly, parts[item.Part], origin);
            component.Transform2 = (MathTransform)math.CreateTransform(transform);
            components.Add(item.Name, component);
            string actualName = component.Name2;
            string instanceSuffix = actualName.Substring(actualName.LastIndexOf('-'));
            component.Name2 = item.Name + instanceSuffix;
            if (item.Role == "Slide")
                AddSlide(doc, assembly, item);
            else
                LockDetail(doc, assembly, components[item.Parent], component, item.Name);
            placed.Add(item.Name, new DetailInstance {
                Name = item.Name, Part = item.Part,
                Group = item.Role == "Slide" ? item.Name : placed[item.Parent].Group,
                Transform = transform
            });
        }

        doc.ClearSelection2(true);
        doc.ForceRebuild3(false);
        VerifyDetailedComponents(assembly, layout);
        CheckJawTravel(doc, layout);
        foreach (var key in placed.Keys)
        {
            double[] pose = (double[])components[key].Transform2.ArrayData;
            if (MaximumDifference(pose, placed[key].Transform, 12) > 0.0001)
                throw new InvalidOperationException("Home pose drifted: " + key);
            placed[key].Transform = pose;
        }
        SetDesktopView(doc);
        Save(doc, assemblyPath);
        var json = new JavaScriptSerializer();
        File.WriteAllText(Path.Combine(folder, "instances.json"), json.Serialize(placed.Values));
        File.WriteAllText(Path.Combine(folder, "part-mass.json"), json.Serialize(massProperties));
    }

    private void ReopenDetail(string folder)
    {
        string path = Path.Combine(folder, "native", DetailedAssembly);
        var model = app.GetOpenDocumentByName(path) as IModelDoc2;
        if (model == null)
        {
            int errors = 0;
            int warnings = 0;
            model = app.OpenDoc6(path, (int)swDocumentTypes_e.swDocASSEMBLY,
                (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errors, ref warnings);
            if (model == null || errors != 0)
                throw new InvalidOperationException("Could not reopen detailed assembly: " + errors);
            ownedDocuments.Add(model.GetTitle());
        }
        VerifyDetailedComponents((IAssemblyDoc)model, ReadDetail(folder));
        Console.WriteLine("Verified native detailed assembly: " + path);
    }

    private void AddSlide(IModelDoc2 model, IAssemblyDoc assembly, DetailPlacement slide)
    {
        var rodShape = specs["GuideRod"].Shapes[0];
        IFace2 rod = FindCylinder(parts["GuideRod"], rodShape);
        IFace2 bore = FindCylinder(parts["FingerSlider"], new ShapeSpec {
            Name = "Upper_guide_bore", Center = new double[] {-0.006,0,0.010},
            Size = new double[] {0.00315,0.014}, Axis = 1
        });
        AddDetailFaceMate(model, assembly, components["UpperGuideRod"], rod, components[slide.Name],
            bore, swMateType_e.swMateCONCENTRIC, slide.Name + "_GuideAxis");
        IFace2 palmTop = FindPlanarFace(parts["ToolCarrier"], 2, 0.0185);
        IFace2 slideTop = FindPlanarFace(parts["FingerSlider"], 2, 0.016);
        AddDetailFaceMate(model, assembly, components["ToolCarrier"], palmTop, components[slide.Name],
            slideTop, swMateType_e.swMatePARALLEL, slide.Name + "_AntiRotation");
    }

    private static IFace2 FindPlanarFace(IModelDoc2 model, int axis, double offset)
    {
        foreach (IBody2 body in (object[])((IPartDoc)model).GetBodies2((int)swBodyType_e.swSolidBody, true))
        {
            foreach (IFace2 face in (object[])body.GetFaces())
            {
                var surface = (ISurface)face.GetSurface();
                if (!surface.IsPlane())
                    continue;
                double[] box = (double[])face.GetBox();
                if (Math.Abs(offset-box[axis]) < GeometryTolerance && Math.Abs(offset-box[axis+3]) < GeometryTolerance)
                    return face;
            }
        }
        throw new InvalidOperationException("Reference face missing in " + model.GetTitle());
    }

    private static void AddDetailFaceMate(IModelDoc2 model, IAssemblyDoc assembly, IComponent2 parent, IFace2 parentFace,
        IComponent2 child, IFace2 childFace, swMateType_e type, string name)
    {
        model.ClearSelection2(true);
        var first = (IEntity)parent.GetCorrespondingEntity(parentFace);
        var second = (IEntity)child.GetCorrespondingEntity(childFace);
        if (first == null || second == null || !first.Select4(false, null) || !second.Select4(true, null))
            throw new InvalidOperationException("Could not select faces for " + name);
        AddDetailMate(assembly, type, name);
    }

    private static void LockDetail(IModelDoc2 model, IAssemblyDoc assembly, IComponent2 parent, IComponent2 child, string name)
    {
        model.ClearSelection2(true);
        if (!parent.Select4(false, null, false) || !child.Select4(true, null, false))
            throw new InvalidOperationException("Could not select " + name);
        AddDetailMate(assembly, swMateType_e.swMateLOCK, name + "_Mount");
    }

    private static void AddDetailMate(IAssemblyDoc assembly, swMateType_e type, string name)
    {
        int error;
        var mate = assembly.AddMate5((int)type, (int)swMateAlign_e.swMateAlignCLOSEST, false,
            0, 0, 0, 0, 0, 0, 0, 0, false, false, 0, out error);
        if (mate == null || error != (int)swAddMateError_e.swAddMateError_NoError)
            throw new InvalidOperationException("Mate " + name + " failed with code " + error);
        ((IFeature)mate).Name = name;
    }

    private void CheckJawTravel(IModelDoc2 model, DetailedArmLayout layout)
    {
        foreach (var item in layout.Placements)
        {
            if (item.Role != "Slide")
                continue;
            IComponent2 jaw = components[item.Name];
            double[] home = placed[item.Name].Transform;
            var closed = (double[])home.Clone();
            closed[10] -= 0.010*Math.Sign(item.Position[1]);
            if (!jaw.SetTransformAndSolve2((MathTransform)math.CreateTransform(closed)))
                throw new InvalidOperationException("Could not close " + item.Name);
            if (MaximumDifference((double[])jaw.Transform2.ArrayData, closed, 12) > 0.0001)
                throw new InvalidOperationException("Incorrect closure for " + item.Name);
            if (!jaw.SetTransformAndSolve2((MathTransform)math.CreateTransform(home)))
                throw new InvalidOperationException("Could not open " + item.Name);
            Console.WriteLine(item.Name + " verified with 10 mm inward slider travel.");
        }
        model.ClearSelection2(true);
        model.ForceRebuild3(false);
    }

    private static void VerifyDetailedComponents(IAssemblyDoc assembly, DetailedArmLayout layout)
    {
        object[] members = (object[])assembly.GetComponents(true);
        int count = layout.Links.Length + layout.Placements.Length;
        if (members == null || members.Length != count)
            throw new InvalidOperationException("Detailed assembly expected " + count + " resolved components.");
        int sliders = 0;
        foreach (IComponent2 member in members)
        {
            if (member.GetModelDoc2() == null)
                throw new InvalidOperationException("Unresolved component " + member.Name2);
            string part = Path.GetFileNameWithoutExtension(member.GetPathName());
            if (part == "D_FingerSlider")
            {
                object[] mates = (object[])member.GetMates();
                bool concentric = false;
                bool parallel = false;
                foreach (IMate2 mate in mates)
                {
                    concentric |= mate.Type == (int)swMateType_e.swMateCONCENTRIC;
                    parallel |= mate.Type == (int)swMateType_e.swMatePARALLEL;
                }
                if (member.IsFixed() || !concentric || !parallel)
                    throw new InvalidOperationException("Slider constraint missing.");
                sliders++;
            }
        }
        if (sliders != 2)
            throw new InvalidOperationException("Both slider components must resolve.");
        Console.WriteLine("Resolved " + count + " components and two linear finger guides.");
    }

    private static double[] Compose(double[] parent, double[] rotation, double[] translation)
    {
        var result = new double[16];
        for (int col = 0; col < 3; col++)
        {
            for (int row = 0; row < 3; row++)
                for (int k = 0; k < 3; k++)
                    result[3*row+col] += rotation[3*row+k]*parent[3*k+col];
            result[9+col] = parent[9+col];
            for (int k = 0; k < 3; k++)
                result[9+col] += translation[k]*parent[3*k+col];
        }
        result[12] = 1;
        return result;
    }

    private static double MaximumDifference(double[] a, double[] b, int count)
    {
        double difference = 0;
        for (int index = 0; index < count; index++)
            difference = Math.Max(difference, Math.Abs(a[index]-b[index]));
        return difference;
    }

    private static void WriteTessellation(IPartDoc part, string file)
    {
        var vertices = part.GetTessTriangles(true) as Array;
        if (vertices == null || vertices.Length == 0 || vertices.Length % 9 != 0)
            throw new InvalidOperationException("Part has no renderable CAD tessellation: " + file);
        using (var writer = new BinaryWriter(File.Create(file)))
        {
            writer.Write(new byte[80]);
            writer.Write((uint)(vertices.Length/9));
            for (int index = 0; index < vertices.Length; index += 9)
            {
                writer.Write(0f);
                writer.Write(0f);
                writer.Write(0f);
                for (int offset = 0; offset < 9; offset++)
                    writer.Write(Convert.ToSingle(vertices.GetValue(index+offset)));
                writer.Write((ushort)0);
            }
        }
    }
}
