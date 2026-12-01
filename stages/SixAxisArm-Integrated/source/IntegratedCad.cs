using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class IntegrationLayout
{
    public LinkSpec[] Parts { get; set; }
    public FitComponent[] Components { get; set; }
    public FitComponent[] MountCandidates { get; set; }
}

public class FitComponent
{
    public string Name { get; set; }
    public string File { get; set; }
    public double[] Transform { get; set; }
}

public partial class ArmCadBuilder
{
    private const string FittedAssembly = "SixAxisArm_J2_Integrated.SLDASM";

    public static void Integrate(string root, string template, string mode)
    {
        if (mode!="Verify")
            WithApplication(builder => builder.BuildIntegration(root, template, mode=="Build"));
        if (mode!="Geometry")
            WithApplication(builder => builder.VerifyIntegration(root));
    }

    private static IntegrationLayout ReadIntegration(string root)
    {
        string data = File.ReadAllText(Path.Combine(root,"source","integration-layout.json"));
        return new JavaScriptSerializer {MaxJsonLength=int.MaxValue}.Deserialize<IntegrationLayout>(data);
    }

    private void BuildIntegration(string root,string template,bool assemble)
    {
        var layout = ReadIntegration(root);
        string cad = Path.Combine(root,"CAD");
        string geometry = Path.Combine(root,"source","geometry");
        foreach (var part in layout.Parts)
        {
            string file=Path.Combine(cad,"parts",part.Name+".SLDPRT");
            EnsureNotOpen(file);
            IModelDoc2 model=File.Exists(file) ? OpenFitDocument(file,swDocumentTypes_e.swDocPART) :
                NewDocument(Path.Combine(template,"gb_part.prtdot"));
            if (model.GetPathName()=="")
            {
                foreach (var shape in part.Shapes)
                {
                    if (shape.Kind=="CutBox") CutRelief(model,shape);
                    else Extrude(model,shape);
                }
                model.MaterialPropertyValues = new double[] {
                    part.Color[0],part.Color[1],part.Color[2],.3,.8,.5,.55,0,0 };
                model.GraphicsRedraw2();
                Save(model,file);
            }
            RecordMass(model,part);
            CaptureMesh((IPartDoc)model,Path.Combine(geometry,part.Name+".stl"));
            lastClose(model);
            Console.WriteLine("CAD interface: "+part.Name);
        }
        File.WriteAllText(Path.Combine(geometry,"interface-mass.json"),new JavaScriptSerializer().Serialize(massProperties));
        string j2=Path.Combine(Directory.GetParent(root).FullName,"SixAxisArm-J2","CAD");
        foreach (string file in Directory.GetFiles(j2,"J2_*.SLDPRT"))
        {
            string name=Path.GetFileNameWithoutExtension(file).Substring(3);
            string exportPath=Path.Combine(geometry,"j2",name+".stl");
            if (File.Exists(exportPath) && File.GetLastWriteTimeUtc(exportPath)>=File.GetLastWriteTimeUtc(file))
                continue;
            EnsureNotOpen(file);
            IModelDoc2 model=OpenFitDocument(file,swDocumentTypes_e.swDocPART);
            CaptureMesh((IPartDoc)model,exportPath);
            lastClose(model);
        }
        Console.WriteLine("Actual J2 and interface solid meshes exported.");
        if (!assemble)
            return;

        string assemblyPath=Path.Combine(cad,FittedAssembly);
        EnsureNotOpen(assemblyPath);
        var doc=NewDocument(Path.Combine(template,"gb_assembly.asmdot"));
        var assembly=(IAssemblyDoc)doc;
        string[] names=new string[layout.Components.Length];
        string[] systems=new string[layout.Components.Length];
        double[] poses=new double[layout.Components.Length*16];
        for (int i=0;i<layout.Components.Length;i++)
        {
            names[i]=Path.GetFullPath(Path.Combine(cad,layout.Components[i].File));
            systems[i]="";
            Array.Copy(layout.Components[i].Transform,0,poses,16*i,16);
        }
        object[] inserted=assembly.AddComponents3(names,poses,systems) as object[];
        if (inserted==null || inserted.Length!=names.Length)
            throw new InvalidOperationException("Could not place the full native fit-check assembly.");
        for (int i=0;i<inserted.Length;i++)
        {
            var component=(IComponent2)inserted[i];
            if (!String.Equals(component.GetPathName(),names[i],StringComparison.OrdinalIgnoreCase))
                throw new InvalidOperationException("Wrong reference for "+layout.Components[i].Name);
            double[] actual=(double[])component.Transform2.ArrayData;
            for (int k=0;k<13;k++)
                if (Math.Abs(actual[k]-poses[16*i+k])>1e-6)
                    throw new InvalidOperationException("Incorrect packaging transform: "+layout.Components[i].Name);
        }
        doc.ClearSelection2(true);
        foreach (IComponent2 component in inserted)
            if (!component.IsFixed() && !component.Select4(true,null,false))
                throw new InvalidOperationException("Could not select a fit-check component.");
        assembly.FixComponent();
        foreach (IComponent2 component in inserted)
        {
            if (component.IsFixed()) continue;
            doc.ClearSelection2(true);
            component.Select4(false,null,false);
            assembly.FixComponent();
        }
        doc.ClearSelection2(true);
        doc.ForceRebuild3(false);
        SetDesktopView(doc);
        Save(doc,assemblyPath);
        Console.WriteLine("Native neutral-fit assembly: "+assemblyPath);
    }

    private IModelDoc2 OpenFitDocument(string path,swDocumentTypes_e type)
    {
        int errors=0,warnings=0;
        var doc=app.OpenDoc6(path,(int)type,(int)swOpenDocOptions_e.swOpenDocOptions_Silent,"",ref errors,ref warnings);
        if (doc==null || errors!=0)
            throw new InvalidOperationException("Cannot open "+path+", error "+errors);
        ownedDocuments.Add(doc.GetTitle());
        return doc;
    }

    private void CutRelief(IModelDoc2 model, ShapeSpec shape)
    {
        model.ClearSelection2(true);
        IFeature plane=FindPlane(model,2);
        if (!plane.Select2(false,0))
            throw new InvalidOperationException("Could not select the rotor relief sketch plane.");
        ISketchManager sketch=model.SketchManager;
        sketch.InsertSketch(false);
        var frame=((ISketch)sketch.ActiveSketch).ModelToSketchTransform;
        double[] first=new double[3], last=new double[3];
        for (int i=0;i<3;i++)
        {
            first[i]=shape.Center[i]-shape.Size[i]/2;
            last[i]=shape.Center[i]+shape.Size[i]/2;
        }
        double[] a=SketchPoint(first,frame),b=SketchPoint(last,frame);
        double start=Math.Min(a[2],b[2]);
        sketch.AddToDB=true;
        sketch.CreateCornerRectangle(a[0],a[1],0,b[0],b[1],0);
        sketch.AddToDB=false;
        IFeature cut=model.FeatureManager.FeatureCut4(true,false,true,0,0,shape.Size[2],shape.Size[2],
            false,false,false,false,0,0,false,false,false,false,false,true,true,
            false,false,false,(int)swStartConditions_e.swStartOffset,Math.Abs(start),start<0,false);
        if (cut==null)
            throw new InvalidOperationException("Could not cut "+shape.Name);
        cut.Name=shape.Name;
    }

    private void lastClose(IModelDoc2 doc)
    {
        string title=doc.GetTitle();
        app.CloseDoc(title);
        ownedDocuments.Remove(title);
    }

    private static void CaptureMesh(IPartDoc part,string output)
    {
        var vertices=part.GetTessTriangles(true) as Array;
        if (vertices==null || vertices.Length==0 || vertices.Length%9!=0)
            throw new InvalidOperationException("CAD solid has no tessellation: "+output);
        using (var writer=new BinaryWriter(File.Create(output)))
        {
            writer.Write(new byte[80]);
            writer.Write((uint)(vertices.Length/9));
            for (int i=0;i<vertices.Length;i+=9)
            {
                writer.Write(0f); writer.Write(0f); writer.Write(0f);
                for (int j=0;j<9;j++)
                    writer.Write(Convert.ToSingle(vertices.GetValue(i+j)));
                writer.Write((ushort)0);
            }
        }
    }

    private void VerifyIntegration(string root)
    {
        string file=Path.Combine(root,"CAD",FittedAssembly);
        EnsureNotOpen(file);
        var doc=OpenFitDocument(file,swDocumentTypes_e.swDocASSEMBLY);
        var components=(object[])((IAssemblyDoc)doc).GetComponents(true);
        var layout=ReadIntegration(root);
        if (components.Length!=layout.Components.Length)
            throw new InvalidOperationException("Fit-check component count changed after reopening.");
        string cad=Path.Combine(root,"CAD");
        var unmatched=new List<object>(components);
        int shoulderPartCount=0;
        foreach (FitComponent expected in layout.Components)
        {
            string reference=Path.GetFullPath(Path.Combine(cad,expected.File));
            int index=unmatched.FindIndex(candidate => Matches((IComponent2)candidate,reference,expected.Transform));
            if (index<0)
                throw new InvalidOperationException("Incorrect or unresolved component after reopening: "+expected.Name);
            var component=(IComponent2)unmatched[index];
            unmatched.RemoveAt(index);
            var shoulder=component.GetModelDoc2() as IAssemblyDoc;
            if (shoulder==null)
                continue;
            var children=(object[])shoulder.GetComponents(true);
            shoulderPartCount=children.Length;
            foreach (IComponent2 child in children)
                if (child.GetModelDoc2()==null)
                    throw new InvalidOperationException("Unresolved module child: "+child.Name2);
        }
        if (shoulderPartCount==0)
            throw new InvalidOperationException("Missing detailed shoulder children.");
        var proof=new {ResolvedTopLevelInstances=components.Length, ShoulderModuleParts=shoulderPartCount,
                       PlacementToleranceMm=.001, NeutralPose=true};
        File.WriteAllText(Path.Combine(root,"output","cad_integration_verification.json"),
            new JavaScriptSerializer().Serialize(proof));
        VerifyMountRelief(root,layout,cad);
        string preview=Path.Combine(root,"output","integrated-j2.png");
        string bmp=preview+".bmp";
        doc.ShowNamedView2("*Isometric",(int)swStandardViews_e.swIsometricView);
        SetDesktopView(doc);
        doc.GraphicsRedraw2();
        if (doc.SaveBMP(bmp,1440,1080))
        {
            using (var image=Image.FromFile(bmp))
                image.Save(preview,ImageFormat.Png);
            File.Delete(bmp);
        }
        Console.WriteLine("Reopened and verified "+components.Length+" top-level placements and "+
                          shoulderPartCount+" resolved shoulder module parts.");
    }

    private static bool Matches(IComponent2 component,string path,double[] expected)
    {
        if (!String.Equals(component.GetPathName(),path,StringComparison.OrdinalIgnoreCase) ||
            !component.IsFixed() || component.GetModelDoc2()==null)
            return false;
        var transform=(double[])component.Transform2.ArrayData;
        for (int i=0;i<13;i++)
            if (Math.Abs(transform[i]-expected[i])>1e-6)
                return false;
        return true;
    }

    private void VerifyMountRelief(string root,IntegrationLayout layout,string cad)
    {
        FitComponent revised=Array.Find(layout.Components,item => item.Name=="J1 mounting disk");
        string original=Path.Combine(cad,"parts","J1_J2MountDisk.SLDPRT");
        IModelDoc2 originalDoc=OpenFitDocument(original,swDocumentTypes_e.swDocPART);
        var originalFit=new FitComponent {Name="Original rotor",File=original,Transform=revised.Transform};
        var before=MountIntersections(cad,originalFit,layout.MountCandidates);
        var after=MountIntersections(cad,revised,layout.MountCandidates);
        var motorParts=Array.FindAll(layout.MountCandidates,item =>
            item.Name=="GearmotorEnvelope" || item.Name=="GearmotorSpindle" ||
            item.Name=="DriverPulley" || item.Name.StartsWith("ServoBolt_",StringComparison.Ordinal));
        var motorSlotCases=new Dictionary<string,Dictionary<string,double>>();
        foreach (double travel in new[]{-.0016,.0016})
        {
            var translated=Array.ConvertAll(motorParts,item => {
                var pose=(double[])item.Transform.Clone();
                pose[11]-=travel;
                return new FitComponent {Name=item.Name,File=item.File,Transform=pose};
            });
            motorSlotCases.Add(travel<0 ? "Minus1p6Mm" : "Plus1p6Mm",MountIntersections(cad,revised,translated));
        }
        string output=Path.Combine(root,"output","j2-strength");
        Directory.CreateDirectory(output);
        var evidence=new {CheckedModuleInstances=layout.MountCandidates.Length,
                          OriginalOverlapMm3=before, RelievedOverlapMm3=after,
                          MotorSlotMovedNativeParts=motorParts.Length, MotorSlotEndOverlapMm3=motorSlotCases};
        File.WriteAllText(Path.Combine(output,"j1_j2_native_interference.json"),
            new JavaScriptSerializer().Serialize(evidence));
        lastClose(originalDoc);
        if (!before.ContainsKey("StationaryFrame") || after.Count!=0 ||
            motorSlotCases["Minus1p6Mm"].Count!=0 || motorSlotCases["Plus1p6Mm"].Count!=0)
            throw new InvalidOperationException("The native rotor interference check did not pass: "+
                                                new JavaScriptSerializer().Serialize(evidence));
        Console.WriteLine("Exact SolidWorks solid intersections: "+before.Count+" before relief, none after relief.");
    }

    private Dictionary<string,double> MountIntersections(string cad,FitComponent disk,FitComponent[] module)
    {
        var hits=new Dictionary<string,double>();
        var rotor=PlacedSolid(cad,disk);
        var rotorBox=(double[])rotor.GetBodyBox();
        foreach (FitComponent item in module)
        {
            IBody2 part=PlacedSolid(cad,item);
            var box=(double[])part.GetBodyBox();
            bool disjoint=false;
            for (int i=0;i<3;i++)
                disjoint|=Math.Min(rotorBox[i+3],box[i+3])-Math.Max(rotorBox[i],box[i])<1e-8;
            if (disjoint) continue;
            int error;
            var intersection=((IBody2)rotor.Copy()).Operations2(
                (int)swBodyOperationType_e.SWBODYINTERSECT,part,out error) as object[];
            if (error==(int)swBodyOperationError_e.swBodyOperationDisjointBodies ||
                error==(int)swBodyOperationError_e.swBodyOperationNoIntersect ||
                error==(int)swBodyOperationError_e.swBodyOperationEmptyBody)
                continue;
            if (error!=0)
                throw new InvalidOperationException("Solid intersection failed for "+item.Name+": "+error);
            double volume=0;
            if (intersection!=null)
                foreach (IBody2 solid in intersection)
                    volume+=((double[])solid.GetMassProperties(1.0))[3]*1e9;
            if (volume>.001)
                hits.Add(item.Name,volume);
        }
        return hits;
    }

    private IBody2 PlacedSolid(string cad,FitComponent item)
    {
        string path=Path.GetFullPath(Path.Combine(cad,item.File));
        var part=app.GetOpenDocumentByName(path) as IPartDoc;
        var bodies=part==null ? null : part.GetBodies2((int)swBodyType_e.swSolidBody,true) as object[];
        if (bodies==null || bodies.Length!=1)
            throw new InvalidOperationException("Expected one resolved native solid for "+item.Name);
        var model=(IBody2)((IBody2)bodies[0]).Copy();
        if (!model.ApplyTransform((MathTransform)math.CreateTransform(item.Transform)))
            throw new InvalidOperationException("Could not transform "+item.Name);
        return model;
    }
}
