using System;
using System.Collections.Generic;
using System.IO;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class DriveArmItem
{
    public string Name { get; set; }
    public string File { get; set; }
    public double[] Transform { get; set; }
}

public class PackagedDriveLayout : InputSupportLayout
{
    public Dictionary<string,string> Files { get; set; }
    public DriveArmItem[] WholeArm { get; set; }
    public DriveArmItem[] ToolProbes { get; set; }
    public string[] Slide { get; set; }
    public string[] AddedFit { get; set; }
    public string[] RemovedWithDrive { get; set; }
    public string[] ServiceSkips { get; set; }
    public string[][] ThreadPairs { get; set; }
    public double[] RemovalStepsMm { get; set; }
}

public partial class ArmCadBuilder
{
    private const string PackageJ2="J2_Packaged_Drive.SLDASM";
    private const string PackageArm="SixAxisArm_J2_Packaged_Drive.SLDASM";

    public static void DriveLayout(string root,string templates,string mode,string refresh)
    {
        var reader=new JavaScriptSerializer {MaxJsonLength=int.MaxValue};
        var layout=reader.Deserialize<PackagedDriveLayout>(
            File.ReadAllText(Path.Combine(root,"source","drive_layout.json")));
        ResolveFilesMap(root, layout.Files);
        ResolveDriveItems(root, layout.WholeArm);
        ResolveDriveItems(root, layout.ToolProbes);
        if (mode=="Mass")
        {
            WithApplication(builder => builder.ExportPackagedDriveMass(root,layout));
            return;
        }
        if (mode!="Verify")
            WithApplication(builder => builder.BuildDriveLayout(root,templates,layout,mode,refresh.Split(',')));
        WithApplication(builder => builder.VerifyDriveLayout(root,layout));
    }

    private void ExportPackagedDriveMass(string root,PackagedDriveLayout layout)
    {
        var model=OpenNewOwned(Path.Combine(root,"CAD",PackageJ2),swDocumentTypes_e.swDocASSEMBLY);
        var assembly=(IAssemblyDoc)model;
        var members=ResolveSupportParts(root,layout.Instances,(object[])assembly.GetComponents(true),
            name=>layout.Files[name]);
        foreach (var spec in layout.Parts)
        {
            var item=Array.Find(layout.Instances,candidate=>candidate.Part==spec.Name);
            if (item==null) continue;
            RecordMass((IModelDoc2)members[item.Name].GetModelDoc2(),new LinkSpec {Name=spec.Name,Density=spec.Density});
        }
        File.WriteAllText(Path.Combine(root,"output","packaged_drive_cad_mass.json"),
            new JavaScriptSerializer().Serialize(massProperties));
        Console.WriteLine("Exported "+massProperties.Count+" drive part inertias from SolidWorks.");
    }

    private void BuildDriveLayout(string root,string templates,PackagedDriveLayout layout,string mode,string[] refresh)
    {
        foreach (var spec in layout.Parts)
        {
            string path=layout.Files[spec.Name];
            if (File.Exists(path) && Array.IndexOf(refresh,spec.Name)<0) continue;
            EnsureNotOpen(path);
            var model=NewDocument(Path.Combine(templates,"gb_part.prtdot"));
            int activationError=0;
            app.ActivateDoc3(model.GetTitle(),false,0,ref activationError);
            foreach (var shape in spec.Shapes)
            {
                try
                {
                    if (shape.Kind=="Profile") ProfileFeature(model,shape);
                    else if (shape.Kind.StartsWith("Cut",StringComparison.Ordinal)) InputCut(model,shape);
                    else Extrude(model,shape);
                }
                catch (Exception error)
                { throw new InvalidOperationException(spec.Name+" / "+shape.Name+": "+error.Message,error); }
            }
            model.MaterialPropertyValues=new[]{spec.Color[0],spec.Color[1],spec.Color[2],.30,.82,.48,.55,0.0,0.0};
            Save(model,path);
            CloseDriveDoc(model);
            Console.WriteLine("Prepared drive part "+spec.Name);
        }
        if (mode!="Build") return;
        BuildSupportAssembly(root,templates,layout.Instances,PackageJ2,name => layout.Files[name]);
        BuildPackagedArm(root,templates,layout.WholeArm);
    }

    private void CloseDriveDoc(IModelDoc2 model)
    {
        string title=model.GetTitle();
        app.CloseDoc(title);
        ownedDocuments.Remove(title);
    }

    private void BuildPackagedArm(string root,string templates,DriveArmItem[] items)
    {
        var model=NewDocument(Path.Combine(templates,"gb_assembly.asmdot"));
        var assembly=(IAssemblyDoc)model;
        string[] files=Array.ConvertAll(items,item=>item.File);
        string[] datums=Array.ConvertAll(items,item=>"");
        var transforms=new double[16*items.Length];
        for (int i=0;i<items.Length;i++)
            Array.Copy(items[i].Transform,0,transforms,16*i,16);
        var added=assembly.AddComponents3(files,transforms,datums) as object[];
        if (added==null || added.Length!=items.Length)
            throw new InvalidOperationException("Full arm did not resolve all input references.");
        for (int i=0;i<items.Length;i++)
        {
            var component=(IComponent2)added[i];
            if (!DrivePoseMatches(component,items[i]))
                throw new InvalidOperationException("Full arm placement differs: "+items[i].Name);
            if (component.IsFixed()) continue;
            model.ClearSelection2(true);
            if (!component.Select4(false,null,false))
                throw new InvalidOperationException("Could not select "+items[i].Name);
            assembly.FixComponent();
        }
        model.ClearSelection2(true);
        model.ForceRebuild3(false);
        SetDesktopView(model);
        Save(model,Path.Combine(root,"CAD",PackageArm));
        Console.WriteLine("Saved "+PackageArm+" with "+items.Length+" placements.");
    }

    private static bool DrivePoseMatches(IComponent2 component,DriveArmItem part)
    {
        if (component.GetModelDoc2()==null ||
            !String.Equals(part.File,component.GetPathName(),StringComparison.OrdinalIgnoreCase))
            return false;
        var actual=(double[])component.Transform2.ArrayData;
        for (int i=0;i<13;i++)
            if (Math.Abs(actual[i]-part.Transform[i])>2e-6) return false;
        return true;
    }

    private void VerifyDriveLayout(string root,PackagedDriveLayout layout)
    {
        var doc=OpenNewOwned(Path.Combine(root,"CAD",PackageJ2),swDocumentTypes_e.swDocASSEMBLY);
        var assembly=(IAssemblyDoc)doc;
        var members=ResolveSupportParts(root,layout.Instances,(object[])assembly.GetComponents(true),
            name => layout.Files[name]);
        var motion=MeasureSupportChain(doc,assembly,members);
        int checkedPairs;
        var collisions=CheckPackagedDrive(root,layout,members,out checkedPairs);
        var geometry=new Dictionary<string,IModelDoc2>();
        foreach (var item in layout.Instances)
            if (Array.IndexOf(layout.AddedFit,item.Name)>=0)
                geometry[item.Part]=(IModelDoc2)members[item.Name].GetModelDoc2();
        foreach (var mesh in geometry)
            ExportDriveMesh(root,mesh.Key,(IPartDoc)mesh.Value);
        string output=Path.Combine(root,"output");
        PointShoulderView(doc,new[]{1.27,.75,-1.5});
        ShoulderPreview(doc,Path.Combine(output,"j2-packaged-drive.png"));
        CloseDriveDoc(doc);

        var arm=OpenNewOwned(Path.Combine(root,"CAD",PackageArm),swDocumentTypes_e.swDocASSEMBLY);
        var placements=new List<object>((object[])((IAssemblyDoc)arm).GetComponents(true));
        if (placements.Count!=layout.WholeArm.Length)
            throw new InvalidOperationException("Unexpected full-arm placement count after reopen.");
        foreach (var item in layout.WholeArm)
        {
            int index=placements.FindIndex(part=>DrivePoseMatches((IComponent2)part,item));
            if (index<0) throw new InvalidOperationException("Unresolved full-arm part "+item.Name);
            placements.RemoveAt(index);
        }
        arm.ShowNamedView2("*Isometric",(int)swStandardViews_e.swIsometricView);
        SetDesktopView(arm);
        arm.GraphicsRedraw2();
        ShoulderPreview(arm,Path.Combine(output,"six-axis-packaged-drive.png"));
        var notes=new {ShoulderInstances=members.Count,WholeArmPlacements=layout.WholeArm.Length,
            MotionColumns=new[]{"MGL output","Independent shaft","15T","60T"},MotionDegrees=motion,
            CheckedPairs=checkedPairs,Overlaps=collisions,ServicePullbackMm=layout.RemovalStepsMm,
            FitScope="Native solids; skips nominal belt tooth overlap and declared thread engagements."};
        File.WriteAllText(Path.Combine(output,"drive_native_verification.json"),
            new JavaScriptSerializer().Serialize(notes));
        foreach (var scenario in collisions)
            if (scenario.Value>0)
                throw new InvalidOperationException("Packaged-drive overlap in "+scenario.Key);
        Console.WriteLine("Reopened the new shoulder and all "+layout.WholeArm.Length+" full-arm placements.");
    }

    private static void ExportDriveMesh(string root,string name,IPartDoc part)
    {
        var triangles=part.GetTessTriangles(true) as Array;
        if (triangles==null || triangles.Length%9!=0 || triangles.Length==0)
            throw new InvalidOperationException("No native tessellation for "+name);
        using (var writer=new BinaryWriter(File.Create(Path.Combine(root,"source","geometry",name+".stl"))))
        {
            writer.Write(new byte[80]);
            writer.Write((uint)(triangles.Length/9));
            for (int i=0;i<triangles.Length;i+=9)
            {
                writer.Write(0f); writer.Write(0f); writer.Write(0f);
                for (int j=0;j<9;j++) writer.Write(Convert.ToSingle(triangles.GetValue(i+j)));
                writer.Write((ushort)0);
            }
        }
    }

    private Dictionary<string,int> CheckPackagedDrive(string root,PackagedDriveLayout layout,
        Dictionary<string,IComponent2> members,out int pairCount)
    {
        pairCount=0;
        var report=new Dictionary<string,int>();
        var oldSolid=new Dictionary<string,IBody2>();
        string yawFile=Array.Find(layout.WholeArm,item=>item.Name=="J1 mounting disk").File;
        var yaw=(IModelDoc2)app.GetOpenDocumentByName(yawFile) ?? OpenNewOwned(yawFile,swDocumentTypes_e.swDocPART);
        oldSolid.Add("J1RelievedMountDisk",SupportSolid(yaw,
            AsTransform(new[]{1.0,0,0,0,0,1,0,-1,0},new[]{0.0,.083,-.025})));
        foreach (var item in layout.Instances)
            if (item.Name!="TimingBelt")
                oldSolid.Add(item.Name,LayoutSolid(item,members,0,0));
        foreach (double travel in new[]{0.0,-layout.SlotTravelMm,layout.SlotTravelMm})
        {
            var solids=new Dictionary<string,IBody2>(oldSolid);
            if (travel!=0)
                foreach (var item in layout.Instances)
                    if (Array.IndexOf(layout.Slide,item.Name)>=0)
                        solids[item.Name]=LayoutSolid(item,members,travel,0);
            string label=travel==0 ? "Nominal" : travel<0 ? "SlideMinus" : "SlidePlus";
            int hits=0;
            var entries=new List<string>(solids.Keys);
            for (int i=0;i<entries.Count;i++)
                for (int j=i+1;j<entries.Count;j++)
                {
                    string a=entries[i], b=entries[j];
                    bool newA=Array.IndexOf(layout.AddedFit,a)>=0, newB=Array.IndexOf(layout.AddedFit,b)>=0;
                    if ((!newA && !newB) || DriveThreadPair(layout,a,b)) continue;
                    if (travel!=0 && (Array.IndexOf(layout.Slide,a)>=0)==(Array.IndexOf(layout.Slide,b)>=0))
                        continue;
                    pairCount++;
                    if (SupportOverlap(solids[a],solids[b],a,b)) hits++;
                }
            report.Add(label,hits);
        }

        foreach (double step in layout.RemovalStepsMm)
        {
            int hits=0;
            foreach (var item in layout.Instances)
            {
                if (Array.IndexOf(layout.RemovedWithDrive,item.Name)<0) continue;
                var moving=LayoutSolid(item,members,0,-step);
                foreach (var stay in oldSolid)
                {
                    if (Array.IndexOf(layout.RemovedWithDrive,stay.Key)>=0 ||
                        Array.IndexOf(layout.ServiceSkips,stay.Key)>=0) continue;
                    pairCount++;
                    if (SupportOverlap(moving,stay.Value,item.Name,stay.Key)) hits++;
                }
            }
            report.Add("Withdrawal"+step.ToString("0")+"mm",hits);
        }
        int toolHits=0;
        foreach (var tool in layout.ToolProbes)
        {
            var model=(IModelDoc2)app.GetOpenDocumentByName(tool.File)
                ?? OpenNewOwned(tool.File,swDocumentTypes_e.swDocPART);
            var probe=SupportSolid(model,tool.Transform);
            foreach (var part in oldSolid)
            {
                pairCount++;
                if (SupportOverlap(probe,part.Value,tool.Name,part.Key)) toolHits++;
            }
        }
        report.Add("ToolAccess",toolHits);
        Console.WriteLine("Native packaged-drive fit: "+new JavaScriptSerializer().Serialize(report));
        return report;
    }

    private IBody2 LayoutSolid(ShoulderItem item,Dictionary<string,IComponent2> members,double yMm,double zMm)
    {
        var pose=AsTransform(item.Rotation,item.Position);
        pose[10]+=yMm/1000;
        pose[11]+=zMm/1000;
        return SupportSolid((IModelDoc2)members[item.Name].GetModelDoc2(),pose);
    }

    private static bool DriveThreadPair(PackagedDriveLayout layout,string a,string b)
    {
        if (ThreadInterface(a,b)) return true;
        foreach (var pair in layout.ThreadPairs)
            if ((a==pair[0] && b==pair[1]) || (a==pair[1] && b==pair[0])) return true;
        return false;
    }

    protected static void ResolveDriveItems(string root, DriveArmItem[] items)
    {
        if (items == null) return;
        foreach (var item in items)
            item.File = ResolveRepoPath(root, item.File);
    }
}
