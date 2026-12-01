using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Imaging;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class ShoulderShape : ShapeSpec
{
    public double[][][] Contours { get; set; }
}

public class ShoulderPart
{
    public string Name { get; set; }
    public double[] Color { get; set; }
    public double Density { get; set; }
    public ShoulderShape[] Shapes { get; set; }
}

public class ShoulderItem
{
    public string Name { get; set; }
    public string Part { get; set; }
    public string Parent { get; set; }
    public double[] Position { get; set; }
    public double[] Rotation { get; set; }
    public string Role { get; set; }
}

public class ShoulderLayout
{
    public ShoulderPart[] Parts { get; set; }
    public ShoulderItem[] Instances { get; set; }
}

public class ShoulderResult
{
    public int PartDesigns { get; set; }
    public int Components { get; set; }
    public double InputDegrees { get; set; }
    public double OutputDegrees { get; set; }
    public double BeltRatio { get; set; }
    public bool MotionVerified { get; set; }
    public bool IndependentSpindlesVerified { get; set; }
    public string MotionNote { get; set; }
}

public partial class ArmCadBuilder
{
    private const string ShoulderFile = "SixAxisArm_J2.SLDASM";
    private const double Radians = Math.PI/180;
    private readonly Dictionary<string, IComponent2> shoulderParts = new Dictionary<string, IComponent2>();
    private readonly Dictionary<string, ShoulderItem> shoulderItems = new Dictionary<string, ShoulderItem>();

    public static void ResetEmptyShoulderSession(int expectedPid)
    {
        ISldWorks active;
        try { active=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application"); }
        catch (COMException)
        {
            active=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        }
        int pid = active.GetProcessID();
        if (pid!=expectedPid)
        {
            Console.WriteLine("SolidWorks resolved to a different session, " + pid + ". No session was closed.");
            return;
        }
        int count = active.GetDocumentCount();
        using (var process=Process.GetProcessById(pid))
        {
            Console.WriteLine("SolidWorks session " + pid + " has " + count + " open documents.");
            if (count!=0 || process.MainWindowHandle!=IntPtr.Zero)
                throw new InvalidOperationException("The SolidWorks session is in use.");
            active.ExitApp();
            if (!process.WaitForExit(12000))
                throw new InvalidOperationException("The empty automation session did not exit.");
        }
    }

    public static void Shoulder(string root, string templates, string mode, string refresh)
    {
        if (mode == "BeltDiagnostic" || mode == "BeltRepair" || mode == "BeltVerify" || mode == "Motion")
        {
            WithApplication(builder => builder.CheckBeltKinematics(root, mode=="Motion"?"BeltVerify":mode));
            return;
        }
        if (mode == "Probe")
        {
            WithApplication(builder => builder.ProbeShoulder(root, templates));
            return;
        }
        if (mode != "Verify")
        {
            Action<ArmCadBuilder> build = builder => builder.BuildShoulder(
                root, templates, mode == "Reuse", refresh.Split(','));
            try { WithApplication(build); }
            catch (Exception error)
            {
                if (!IsComServerFault(error))
                    throw;
                Console.WriteLine("Restarting the CAD operation after a transient SolidWorks COM failure.");
                Thread.Sleep(1800);
                WithApplication(build);
            }
        }
        WithApplication(builder => builder.OpenShoulder(root, true));
    }

    private static bool IsComServerFault(Exception error)
    {
        for (Exception next=error; next!=null; next=next.InnerException)
        {
            var com = next as COMException;
            if (com != null && com.ErrorCode == unchecked((int)0x80010105))
                return true;
        }
        return false;
    }

    private void ProbeShoulder(string root, string templates)
    {
        IModelDoc2 solid = NewDocument(Path.Combine(templates, "gb_part.prtdot"));
        Extrude(solid, new ShapeSpec {
            Name = "CAD_probe", Kind = "Cylinder", Axis = 2,
            Center = new double[] {0,0,0.0015}, Size = new double[] {0.006,0.003}
        });
        Console.WriteLine("SolidWorks " + app.RevisionNumber() + " created a native solid.");
    }

    private static ShoulderLayout GetShoulderLayout(string root)
    {
        var data = File.ReadAllText(Path.Combine(root, "source", "j2-layout.json"));
        return new JavaScriptSerializer {MaxJsonLength = int.MaxValue}.Deserialize<ShoulderLayout>(data);
    }

    private void BuildShoulder(string root, string templates, bool reuse, string[] refresh)
    {
        ShoulderLayout layout = GetShoulderLayout(root);
        string folder = Path.Combine(root, "CAD");
        string assemblyPath = Path.Combine(folder, ShoulderFile);
        EnsureNotOpen(assemblyPath);
        foreach (var spec in layout.Parts)
        {
            string path = Path.Combine(folder, "J2_" + spec.Name + ".SLDPRT");
            EnsureNotOpen(path);
            IModelDoc2 model;
            if (reuse && File.Exists(path) && Array.IndexOf(refresh, spec.Name)<0)
                model = OpenNewOwned(path, swDocumentTypes_e.swDocPART);
            else
            {
                model = NewDocument(Path.Combine(templates, "gb_part.prtdot"));
                int activationError=0;
                app.ActivateDoc3(model.GetTitle(),false,0,ref activationError);
                foreach (var shape in spec.Shapes)
                {
                    try
                    {
                        if (shape.Kind == "Profile")
                            ProfileFeature(model, shape);
                        else
                            Extrude(model, shape);
                    }
                    catch (Exception problem)
                    {
                        throw new InvalidOperationException(spec.Name + " / " + shape.Name + ": " + problem.Message, problem);
                    }
                }
                model.MaterialPropertyValues = new double[] {
                    spec.Color[0], spec.Color[1], spec.Color[2], 0.3, 0.83, 0.46, 0.58, 0, 0
                };
                model.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
                model.ViewZoomtofit2();
                Save(model, path);
                Console.WriteLine("Native J2 part: " + spec.Name);
            }
            RecordMass(model, new LinkSpec {Name=spec.Name, Density=spec.Density});
            parts.Add(spec.Name, model);
        }

        IModelDoc2 assembly = NewDocument(Path.Combine(templates, "gb_assembly.asmdot"));
        IAssemblyDoc document = (IAssemblyDoc)assembly;
        foreach (var item in layout.Instances)
        {
            var component = Insert(document, parts[item.Part], item.Position);
            component.Transform2 = (MathTransform)math.CreateTransform(AsTransform(item.Rotation, item.Position));
            shoulderParts.Add(item.Name, component);
            shoulderItems.Add(item.Name, item);
            if (item.Role == "Anchor")
            {
                if (!component.IsFixed())
                {
                    assembly.ClearSelection2(true);
                    component.Select4(false, null, false);
                    document.FixComponent();
                }
            }
            else if (item.Role == "OutputPivot")
                AddPivot(assembly, document, item, 24, 7.5, "RearRetainer", -41);
            else if (item.Role == "InputPivot")
                AddPivot(assembly, document, item, 18.5, 4, "GearmotorEnvelope", -70);
            else
                AddMount(assembly, document, shoulderParts[item.Parent], component, item.Name);
        }
        AddBeltMate(assembly, document);
        assembly.ClearSelection2(true);
        assembly.ForceRebuild3(false);
        ConfirmHome(layout);
        PointShoulderView(assembly, new double[] {1.05,-.35,-1.75});
        assembly.NameView("Transmission bay");
        Save(assembly, assemblyPath);
        var json = new JavaScriptSerializer();
        File.WriteAllText(Path.Combine(root, "output", "CAD_mass_properties.json"), json.Serialize(massProperties));
        Console.WriteLine("Native assembly written: " + assemblyPath);
        var transmission=(IFeature)document.FeatureByName("Open_belt_15T_to_60T");
        ValidateAndRepairBelt(root,assemblyPath,assembly,document,shoulderParts["StationaryFrame"],
            shoulderParts["GearmotorSpindle"],shoulderParts["OutputSpindle"],transmission,null,true);
    }

    private IModelDoc2 OpenNewOwned(string path, swDocumentTypes_e type)
    {
        int errors=0, warnings=0;
        IModelDoc2 doc = app.OpenDoc6(path, (int)type,
            (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errors, ref warnings);
        if (doc == null || errors != 0)
            throw new InvalidOperationException("Could not open " + path + ". Error " + errors);
        ownedDocuments.Add(doc.GetTitle());
        return doc;
    }

    private void ProfileFeature(IModelDoc2 model, ShoulderShape shape)
    {
        model.ClearSelection2(true);
        if (!FindPlane(model,shape.Axis).Select2(false,0))
            throw new InvalidOperationException("Profile plane cannot be selected.");
        ISketchManager sketch = model.SketchManager;
        sketch.InsertSketch(false);
        var transform = ((ISketch)sketch.ActiveSketch).ModelToSketchTransform;
        double[] center = SketchPoint(shape.Center, transform);
        sketch.AddToDB = true;
        foreach (var loop in shape.Contours)
        {
            var vertices = new double[loop.Length][];
            for (int i=0;i<loop.Length;i++)
                vertices[i] = SketchPoint(loop[i],transform);
            for (int i=0;i<vertices.Length;i++)
            {
                double[] a=vertices[i], b=vertices[(i+1)%vertices.Length];
                if (sketch.CreateLine(a[0],a[1],0,b[0],b[1],0) == null)
                    throw new InvalidOperationException("A polygon edge could not be created.");
            }
        }
        foreach (var hole in shape.Holes)
        {
            double[] p = SketchPoint(hole.Center, transform);
            sketch.CreateCircleByRadius(p[0],p[1],0,hole.Radius);
        }
        sketch.AddToDB = false;
        double depth=shape.Size[1], start=center[2]-depth/2;
        int method = Math.Abs(start)>1e-8 ? (int)swStartConditions_e.swStartOffset : 0;
        var feature = model.FeatureManager.FeatureExtrusion2(true,false,false,0,0,depth,depth,
            false,false,false,false,0,0,false,false,false,false,true,true,true,method,Math.Abs(start),start<0);
        if (feature == null)
            throw new InvalidOperationException("Polygon extrusion did not produce a solid.");
        feature.Name=shape.Name;
    }

    private static double[] AsTransform(double[] rotation, double[] position)
    {
        var values = new double[16];
        Array.Copy(rotation,values,9);
        Array.Copy(position,0,values,9,3);
        values[12]=1.0;
        return values;
    }

    private void AddPivot(IModelDoc2 model, IAssemblyDoc assembly, ShoulderItem moving,
        double outerRadiusMm, double shaftRadiusMm, string axialReference, double seatMm)
    {
        var fixedItem = shoulderItems[moving.Parent];
        double fixedRadius = outerRadiusMm/1000;
        double shaftRadius = shaftRadiusMm/1000;
        IComponent2 stationary = shoulderParts[moving.Parent];
        IComponent2 rotor = shoulderParts[moving.Name];
        IFace2 holder = AxisFace(parts[fixedItem.Part], fixedRadius);
        IFace2 shaft = AxisFace(parts[moving.Part], shaftRadius);
        FacePair(model,stationary,holder,rotor,shaft);
        MakeMate(assembly,swMateType_e.swMateCONCENTRIC,moving.Name+"_Concentric",0,0,0,false);
        var axialPart=shoulderItems[axialReference];
        FacePair(model,shoulderParts[axialReference],ZFace(parts[axialPart.Part],seatMm/1000),
            rotor,ZFace(parts[moving.Part],seatMm/1000));
        MakeMate(assembly,swMateType_e.swMateCOINCIDENT,
            moving.Name+"_AxialLocator",0,0,0,false);
    }

    private void AddBeltMate(IModelDoc2 model, IAssemblyDoc assembly)
    {
        FacePair(model,shoulderParts["GearmotorSpindle"],AxisFace(parts["GearmotorSpindle"],.004),
            shoulderParts["OutputSpindle"],AxisFace(parts["OutputSpindle"],.0075));
        MakeMate(assembly,swMateType_e.swMateGEAR,"Open_belt_15T_to_60T",0,15,60,true);
    }

    private static IFace2 AxisFace(IModelDoc2 model, double radius)
    {
        return FindCylinder(model, new ShapeSpec {
            Name = model.GetTitle()+" coaxial journal",
            Axis = 2, Size = new double[] {radius,0}, Center = new double[] {0,0,0}
        });
    }

    private static IFace2 ZFace(IModelDoc2 model, double plane)
    {
        foreach (IBody2 body in (object[])((IPartDoc)model).GetBodies2((int)swBodyType_e.swSolidBody,true))
        {
            foreach (IFace2 face in (object[])body.GetFaces())
            {
                var surface = (ISurface)face.GetSurface();
                if (!surface.IsPlane())
                    continue;
                double[] a = (double[])surface.PlaneParams;
                if (Math.Abs(a[2]) > .99 && Math.Abs(a[5]-plane) < 1e-7)
                {
                    double[] box=(double[])face.GetBox();
                    if (box[0]<0 && box[1]<0 && box[3]>0 && box[4]>0)
                        return face;
                }
            }
        }
        throw new InvalidOperationException("Axial plane missing at " + plane + " in " + model.GetTitle());
    }

    private static void FacePair(IModelDoc2 doc,IComponent2 a,IFace2 af,IComponent2 b,IFace2 bf)
    {
        doc.ClearSelection2(true);
        var left=(IEntity)a.GetCorrespondingEntity(af);
        var right=(IEntity)b.GetCorrespondingEntity(bf);
        if (left==null || right==null || !left.Select4(false,null) || !right.Select4(true,null))
            throw new InvalidOperationException("Could not select joint faces.");
    }

    private static void AddMount(IModelDoc2 doc,IAssemblyDoc assembly,IComponent2 anchor,IComponent2 component,string label)
    {
        doc.ClearSelection2(true);
        if (!anchor.Select4(false,null,false) || !component.Select4(true,null,false))
            throw new InvalidOperationException("Mount selection failed: " + label);
        MakeMate(assembly,swMateType_e.swMateLOCK,label+"_Mount",0,0,0,false);
    }

    private static void MakeMate(IAssemblyDoc assembly,swMateType_e type,string name,double length,
        double numerator,double denominator,bool flip)
    {
        int error;
        var result=assembly.AddMate5((int)type,(int)swMateAlign_e.swMateAlignCLOSEST,flip,
            length,0,0,numerator,denominator,0,0,0,false,false,0,out error);
        if (result==null || error!=(int)swAddMateError_e.swAddMateError_NoError)
            throw new InvalidOperationException(name + " failed with SolidWorks mate code " + error);
        ((IFeature)result).Name=name;
    }

    private static double AngularPosition(IComponent2 item)
    {
        double[] t=(double[])item.Transform2.ArrayData;
        return Math.Atan2(t[1],t[0]);
    }

    private static void SetFeatureState(IFeature feature,bool active)
    {
        int action=(int)(active?swFeatureSuppressionAction_e.swUnSuppressFeature:swFeatureSuppressionAction_e.swSuppressFeature);
        if (!feature.SetSuppression2(action,(int)swInConfigurationOpts_e.swThisConfiguration,null))
            throw new InvalidOperationException("Could not switch feature " + feature.Name);
    }

    private bool CheckFreeSpindle(IComponent2 component)
    {
        double[] home=(double[])component.Transform2.ArrayData;
        double begin=AngularPosition(component);
        var trial=(double[])home.Clone();
        double a=begin+8*Radians;
        trial[0]=Math.Cos(a); trial[1]=Math.Sin(a);
        trial[3]=-Math.Sin(a); trial[4]=Math.Cos(a);
        bool moved=component.SetTransformAndSolve2((MathTransform)math.CreateTransform(trial));
        double measured=(AngularPosition(component)-begin)/Radians;
        bool returned=component.SetTransformAndSolve2((MathTransform)math.CreateTransform(home));
        Console.WriteLine(component.Name2 + " separate rotation " + measured.ToString("F3") + " deg.");
        return moved && returned && Math.Abs(measured-8)<.01;
    }

    private void ConfirmHome(ShoulderLayout layout)
    {
        foreach (var item in layout.Instances)
        {
            double[] actual=(double[])shoulderParts[item.Name].Transform2.ArrayData;
            double[] target=AsTransform(item.Rotation,item.Position);
            for (int n=0;n<12;n++)
                if (Math.Abs(actual[n]-target[n])>0.0001)
                    throw new InvalidOperationException("Unexpected position after mates: " + item.Name + " index " +
                        n + ", got " + actual[n] + ", expected " + target[n]);
        }
    }

    private void OpenShoulder(string root,bool previews)
    {
        string path=Path.Combine(root,"CAD",ShoulderFile);
        var existing=app.GetOpenDocumentByName(path) as IModelDoc2;
        IModelDoc2 doc=existing ?? OpenNewOwned(path,swDocumentTypes_e.swDocASSEMBLY);
        var assembly=(IAssemblyDoc)doc;
        ShoulderLayout layout=GetShoulderLayout(root);
        var children=(object[])assembly.GetComponents(true);
        if (children.Length!=layout.Instances.Length)
            throw new InvalidOperationException("Unexpected assembly count.");
        foreach (IComponent2 component in children)
        {
            if (component.GetModelDoc2()==null)
                throw new InvalidOperationException("Unresolved J2 part: " + component.Name2);
        }
        if (assembly.FeatureByName("Open_belt_15T_to_60T")==null &&
            assembly.FeatureByName("Synchronous_belt_constraint")==null)
            throw new InvalidOperationException("No belt relation is present in the assembly tree.");
        Console.WriteLine("Reopened " + children.Length + " resolved J2 components; found the belt relation in the tree.");
        if (previews && existing==null)
        {
            string output=Path.Combine(root,"output");
            PointShoulderView(doc,new double[] {1.05,-.35,-1.75});
            ShoulderPreview(doc,Path.Combine(output,"drive-side.png"));
            PointShoulderView(doc,new double[] {-1.2,-.35,1.7});
            ShoulderPreview(doc,Path.Combine(output,"output-side.png"));
        }
    }

    private void PointShoulderView(IModelDoc2 doc,double[] viewDirection)
    {
        double[] look=Unit(viewDirection);
        double[] right=Unit(Cross(new double[] {0,-1,0},look));
        double[] up=Cross(look,right);
        var view=(IModelView)doc.ActiveView;
        view.Orientation3=(MathTransform)math.CreateTransform(new double[] {
            right[0],up[0],look[0],right[1],up[1],look[1],right[2],up[2],look[2],0,0,0,1,0,0,0
        });
        doc.ViewZoomtofit2();
        doc.GraphicsRedraw2();
    }

    private static double[] Unit(double[] v)
    {
        double norm=Math.Sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
        return new double[] {v[0]/norm,v[1]/norm,v[2]/norm};
    }

    private static double[] Cross(double[] x,double[] y)
    {
        return new double[] {x[1]*y[2]-x[2]*y[1],x[2]*y[0]-x[0]*y[2],x[0]*y[1]-x[1]*y[0]};
    }

    private static void ShoulderPreview(IModelDoc2 model,string output)
    {
        string temp=output+".bmp";
        try
        {
            if (!model.SaveBMP(temp,1440,1080))
                throw new InvalidOperationException("SolidWorks preview export failed.");
            using (var bitmap=Image.FromFile(temp))
                bitmap.Save(output,ImageFormat.Png);
            Console.WriteLine("Native CAD preview: " + output);
        }
        finally
        {
            if (File.Exists(temp)) File.Delete(temp);
        }
    }
}
