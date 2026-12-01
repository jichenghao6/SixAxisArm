using System;
using System.Collections.Generic;
using System.IO;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class InputSupportLayout : ShoulderLayout
{
    public string[] Reused { get; set; }
    public string[] Added { get; set; }
    public double DriverCenterMm { get; set; }
    public double BeltPlaneMm { get; set; }
    public double FrontBearingCenterMm { get; set; }
    public double RearBearingCenterMm { get; set; }
    public double SlotTravelMm { get; set; }
}

public partial class ArmCadBuilder
{
    private const string IndependentFile="J2_Independent_Input_Support.SLDASM";
    private const string DetailFile="J2_Input_Support_Detail.SLDASM";
    private const string InputMate="Input_15T_to_J2_60T";
    private const string SupportTune="Support_Temporary_Motion_Test";

    public static void InputSupport(string root,string templates,string mode,string refresh)
    {
        var serializer=new JavaScriptSerializer {MaxJsonLength=int.MaxValue};
        var layout=serializer.Deserialize<InputSupportLayout>(
            File.ReadAllText(Path.Combine(root,"source","support_layout.json")));
        if (mode!="Verify")
            WithApplication(builder => builder.BuildInputSupport(root,templates,layout,refresh.Split(','),mode=="Build"));
        WithApplication(builder => builder.VerifyInputSupport(root,layout));
    }

    private static string SupportPart(string root,string name)
    {
        return Path.Combine(root,"CAD","ID_"+name+".SLDPRT");
    }

    private void BuildInputSupport(string root,string templates,InputSupportLayout layout,string[] refresh,bool assemble)
    {
        foreach (var spec in layout.Parts)
        {
            string path=SupportPart(root,spec.Name);
            if (File.Exists(path) && Array.IndexOf(refresh,spec.Name)<0)
                continue;
            EnsureNotOpen(path);
            IModelDoc2 model=NewDocument(Path.Combine(templates,"gb_part.prtdot"));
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
            model.MaterialPropertyValues=new double[]{
                spec.Color[0],spec.Color[1],spec.Color[2],.30,.8,.5,.62,0,0};
            model.ShowNamedView2("*Isometric",(int)swStandardViews_e.swIsometricView);
            model.ViewZoomtofit2();
            Save(model,path);
            string title=model.GetTitle();
            app.CloseDoc(title);
            ownedDocuments.Remove(title);
            Console.WriteLine("Prepared "+spec.Name);
        }
        if (!assemble)
            return;
        var seeds=Array.FindAll(layout.Instances,
            item => item.Name=="MotorPlate" || Array.IndexOf(layout.Added,item.Name)>=0);
        Console.WriteLine("Loading components as references within the assembly.");
        BuildSupportAssembly(root,templates,layout.Instances,IndependentFile);
        BuildSupportAssembly(root,templates,seeds,DetailFile);
    }

    private void InputCut(IModelDoc2 model,ShoulderShape shape)
    {
        model.ClearSelection2(true);
        if (!FindPlane(model,shape.Axis).Select2(false,0))
            throw new InvalidOperationException("Could not select the cut plane.");
        var sketch=model.SketchManager;
        sketch.InsertSketch(false);
        var frame=((ISketch)sketch.ActiveSketch).ModelToSketchTransform;
        var center=SketchPoint(shape.Center,frame);
        bool circular=shape.Kind=="CutCylinder";
        double depth=circular ? shape.Size[1] : shape.Size[shape.Axis];
        sketch.AddToDB=true;
        if (circular)
            sketch.CreateCircleByRadius(center[0],center[1],0,shape.Size[0]);
        else
        {
            double[] first=new double[3],last=new double[3];
            for (int i=0;i<3;i++)
            {
                first[i]=shape.Center[i]-shape.Size[i]/2;
                last[i]=shape.Center[i]+shape.Size[i]/2;
            }
            var a=SketchPoint(first,frame);
            var b=SketchPoint(last,frame);
            sketch.CreateCornerRectangle(a[0],a[1],0,b[0],b[1],0);
        }
        sketch.AddToDB=false;
        double start=center[2]-depth/2;
        int method=Math.Abs(start)>1e-8 ? (int)swStartConditions_e.swStartOffset : 0;
        var cut=model.FeatureManager.FeatureCut4(true,false,true,0,0,depth,depth,
            false,false,false,false,0,0,false,false,false,false,false,true,true,
            false,false,false,method,Math.Abs(start),start<0,false);
        if (cut==null) throw new InvalidOperationException("SolidWorks could not make the native cut.");
        cut.Name=shape.Name;
    }

    private void BuildSupportAssembly(string root,string templates,ShoulderItem[] items,string name,
        Func<string,string> resolve=null)
    {
        string path=Path.Combine(root,"CAD",name);
        EnsureNotOpen(path);
        shoulderParts.Clear();
        shoulderItems.Clear();
        parts.Clear();
        IModelDoc2 doc=NewDocument(Path.Combine(templates,"gb_assembly.asmdot"));
        IAssemblyDoc asm=(IAssemblyDoc)doc;
        var paths=new string[items.Length];
        var datums=new string[items.Length];
        var poses=new double[16*items.Length];
        for (int i=0;i<items.Length;i++)
        {
            paths[i]=resolve==null ? SupportPart(root,items[i].Part) : resolve(items[i].Part);
            datums[i]="";
            Array.Copy(AsTransform(items[i].Rotation,items[i].Position),0,poses,16*i,16);
        }
        var placed=asm.AddComponents3(paths,poses,datums) as object[];
        if (placed==null || placed.Length!=items.Length)
            throw new InvalidOperationException("Assembly placement did not resolve all components.");
        for (int i=0;i<items.Length;i++)
        {
            var candidate=(IComponent2)placed[i];
            if (!String.Equals(candidate.GetPathName(),paths[i],StringComparison.OrdinalIgnoreCase))
                throw new InvalidOperationException("Unexpected component "+items[i].Name);
            var model=(IModelDoc2)candidate.GetModelDoc2();
            if (model==null)
                throw new InvalidOperationException("Unresolved component document: "+items[i].Name);
            if (!parts.ContainsKey(items[i].Part))
                parts.Add(items[i].Part,model);
            shoulderParts.Add(items[i].Name,candidate);
            shoulderItems.Add(items[i].Name,items[i]);
        }
        foreach (var item in items)
        {
            IComponent2 placedPart=shoulderParts[item.Name];
            if (item.Role=="Anchor" || !shoulderParts.ContainsKey(item.Parent))
            {
                if (!placedPart.IsFixed())
                {
                    doc.ClearSelection2(true);
                    if (!placedPart.Select4(false,null,false)) throw new InvalidOperationException("Could not select anchor.");
                    asm.FixComponent();
                }
            }
            else if (item.Role=="OutputPivot")
                AddPivot(doc,asm,item,24,7.5,"RearRetainer",-41);
            else if (item.Role=="IndependentPivot")
                InputShaftPivot(doc,asm);
            else
                AddMount(doc,asm,shoulderParts[item.Parent],placedPart,item.Name);
        }
        if (shoulderParts.ContainsKey("OutputSpindle"))
        {
            FacePair(doc,shoulderParts["SupportedInput"],AxisFace(parts["IndependentInputShaft"],.004),
                shoulderParts["OutputSpindle"],AxisFace(parts["OutputSpindle"],.0075));
            MakeMate(asm,swMateType_e.swMateGEAR,InputMate,0,15,60,true);
        }
        doc.ClearSelection2(true);
        doc.ForceRebuild3(false);
        ConfirmHome(new ShoulderLayout {Instances=items});
        PointShoulderView(doc,new double[]{1.30,.75,-1.53});
        doc.NameView("Independent drive");
        Save(doc,path);
        Console.WriteLine("Saved "+name+" with "+items.Length+" resolved placements.");
    }

    private void InputShaftPivot(IModelDoc2 doc,IAssemblyDoc asm)
    {
        IComponent2 input=shoulderParts["SupportedInput"];
        IModelDoc2 shaft=parts["IndependentInputShaft"];
        FacePair(doc,shoulderParts["InputCarrier"],AxisFace(parts[shoulderItems["InputCarrier"].Part],.008025),
            input,AxisFace(shaft,.004));
        MakeMate(asm,swMateType_e.swMateCONCENTRIC,"Supported_input_axis",0,0,0,false);
        FacePair(doc,shoulderParts["RearInputBearing"],ZFace(parts["Bearing688Envelope"],.0025),
            input,ZFace(shaft,-.08455));
        MakeMate(asm,swMateType_e.swMateCOINCIDENT,"Supported_input_thrust_locator",0,0,0,false);
    }

    private void VerifyInputSupport(string root,InputSupportLayout layout)
    {
        var doc=OpenNewOwned(Path.Combine(root,"CAD",IndependentFile),swDocumentTypes_e.swDocASSEMBLY);
        var asm=(IAssemblyDoc)doc;
        var children=(object[])asm.GetComponents(true);
        if (children.Length!=layout.Instances.Length)
            throw new InvalidOperationException("The reopened shoulder assembly has different component counts.");
        var members=ResolveSupportParts(root,layout.Instances,children);
        var motion=MeasureSupportChain(doc,asm,members);
        if (motion==null)
            throw new InvalidOperationException("No valid transmission motion was measured.");
        int testedPairs;
        var clashes=CheckSupportFit(root,members,layout,out testedPairs);
        string output=Path.Combine(root,"output");
        var proof=new {
            ResolvedInstances=children.Length, NewPartDesigns=layout.Parts.Length,
            ReusedPartDesigns=layout.Reused.Length, DriverCenterMm=layout.DriverCenterMm,
            BeltPlaneMm=layout.BeltPlaneMm, BearingSpanMm=layout.FrontBearingCenterMm-layout.RearBearingCenterMm,
            PulleyOverhangMm=layout.BeltPlaneMm-layout.FrontBearingCenterMm,
            SlotTravelEachWayMm=layout.SlotTravelMm,
            MotionColumnOrder=new[]{"ReducerGauge","IndependentShaft","Driver15T","Driven60T"},
            MotionDegrees=motion, CheckedPairs=testedPairs, SolidOverlapCounts=clashes,
            FitScope="Retained shoulder hardware and relieved yaw disk. Thread engagements and the nominal timing belt are omitted."
        };
        File.WriteAllText(Path.Combine(output,"input_support_verification.json"),
            new JavaScriptSerializer().Serialize(proof));
        if (clashes.Values.Count==0 || Array.Exists(new List<int>(clashes.Values).ToArray(),count=>count>0))
            throw new InvalidOperationException("An unintended overlap was found in the support fits.");
        foreach (var spec in layout.Parts)
        {
            var item=Array.Find(layout.Instances,candidate => candidate.Part==spec.Name);
            RecordMass((IModelDoc2)members[item.Name].GetModelDoc2(),new LinkSpec {Name=spec.Name,Density=spec.Density});
        }
        File.WriteAllText(Path.Combine(output,"input_support_cad_mass.json"),
            new JavaScriptSerializer().Serialize(massProperties));
        PointShoulderView(doc,new double[]{1.30,.75,-1.53});
        ShoulderPreview(doc,Path.Combine(output,"j2-installed-input-support.png"));
        var detail=OpenNewOwned(Path.Combine(root,"CAD",DetailFile),swDocumentTypes_e.swDocASSEMBLY);
        var detailItems=Array.FindAll(layout.Instances,
            item => item.Name=="MotorPlate" || Array.IndexOf(layout.Added,item.Name)>=0);
        ResolveSupportParts(root,detailItems,(object[])((IAssemblyDoc)detail).GetComponents(true));
        PointShoulderView(detail,new double[]{1.5,.85,-1.40});
        ShoulderPreview(detail,Path.Combine(output,"input-support-detail.png"));
        Console.WriteLine("Reopened both native assemblies and verified their positions and input support.");
    }

    private static Dictionary<string,IComponent2> ResolveSupportParts(string root,ShoulderItem[] items,object[] children,
        Func<string,string> resolve=null)
    {
        if (children.Length!=items.Length)
            throw new InvalidOperationException("Component count differs from support layout.");
        var candidates=new List<object>(children);
        var result=new Dictionary<string,IComponent2>();
        foreach (var item in items)
        {
            string path=resolve==null ? SupportPart(root,item.Part) : resolve(item.Part);
            double[] pose=AsTransform(item.Rotation,item.Position);
            int index=candidates.FindIndex(child => {
                var component=(IComponent2)child;
                if (!String.Equals(component.GetPathName(),path,StringComparison.OrdinalIgnoreCase) ||
                    component.GetModelDoc2()==null) return false;
                var data=(double[])component.Transform2.ArrayData;
                for (int axis=0;axis<13;axis++)
                    if (Math.Abs(pose[axis]-data[axis])>2e-6) return false;
                return true;
            });
            if (index<0) throw new InvalidOperationException("Unresolved or misplaced physical part: "+item.Name);
            result.Add(item.Name,(IComponent2)candidates[index]);
            candidates.RemoveAt(index);
        }
        return result;
    }

    private double[][] MeasureSupportChain(IModelDoc2 doc,IAssemblyDoc asm,Dictionary<string,IComponent2> partsByName)
    {
        IComponent2 gauge=partsByName["ReducerOutputGauge"];
        IComponent2 input=partsByName["SupportedInput"];
        IComponent2 pulley=partsByName["KeyedDriver15T"];
        IComponent2 output=partsByName["OutputSpindle"];
        var relation=(IFeature)asm.FeatureByName(InputMate);
        if (relation==null || relation.IsSuppressed())
            throw new InvalidOperationException("No live 15:60 ratio in the reopened assembly.");
        var drive=AddDriveAngle(doc,asm,partsByName["StationaryFrame"],gauge,SupportTune);
        var results=new List<double[]>();
        try
        {
            var chain=new[]{gauge,input,pulley,output};
            double[] zero=Array.ConvertAll(chain,AngularPosition);
            foreach (double angle in new[]{50.0,130.0})
            {
                SetDriveAngle(drive,angle);
                doc.ForceRebuild3(false);
                var sample=new double[chain.Length];
                for (int i=0;i<chain.Length;i++) sample[i]=(AngularPosition(chain[i])-zero[i])/Radians;
                if (Math.Abs(Math.Abs(sample[0])-40)>.025 || Math.Abs(sample[1]-sample[0])>.025 ||
                    Math.Abs(sample[2]-sample[0])>.025 || Math.Abs(sample[3]-sample[0]/4)>.025)
                    throw new InvalidOperationException("Incorrect coupling / belt motion: "+String.Join(", ",sample));
                Console.WriteLine("Gauge, shaft, 15T and 60T rotations: "+String.Join(", ",sample));
                results.Add(sample);
                SetDriveAngle(drive,90);
                doc.ForceRebuild3(false);
            }
        }
        finally { RemoveBeltTestDriver(doc,asm,SupportTune); }
        return results.ToArray();
    }

    private Dictionary<string,int> CheckSupportFit(string root,Dictionary<string,IComponent2> partsByName,
        InputSupportLayout layout,out int pairs)
    {
        string integrated=Path.Combine(Directory.GetParent(root).FullName,"SixAxisArm-Integrated",
            "CAD","parts","J1_J2RelievedMountDisk.SLDPRT");
        var yaw=(IModelDoc2)app.GetOpenDocumentByName(integrated)
            ?? OpenNewOwned(integrated,swDocumentTypes_e.swDocPART);
        // World yaw rotor transform, expressed at the shoulder module datum.
        var yawPose=AsTransform(new[]{1.0,0,0,0,0,1,0,-1,0},new[]{0.0,.083,-.025});
        var fixedParts=new Dictionary<string,IBody2>();
        foreach (var item in layout.Instances)
        {
            if (Array.IndexOf(layout.Added,item.Name)>=0 || item.Name=="TimingBelt")
                continue;
            fixedParts.Add(item.Name,SupportSolid((IModelDoc2)partsByName[item.Name].GetModelDoc2(),
                AsTransform(item.Rotation,item.Position)));
        }
        fixedParts.Add("J1RelievedMountDisk",SupportSolid(yaw,yawPose));
        var hits=new Dictionary<string,int>();
        pairs=0;
        foreach (double travel in new[]{0.0,-layout.SlotTravelMm,layout.SlotTravelMm})
        {
            string label=travel==0 ? "Nominal" : travel<0 ? "SlotMinus" : "SlotPlus";
            int collisions=0;
            var moving=new Dictionary<string,IBody2>();
            foreach (var item in layout.Instances)
            {
                if (Array.IndexOf(layout.Added,item.Name)<0)
                    continue;
                var pose=AsTransform(item.Rotation,item.Position);
                pose[10]+=travel/1000;
                moving.Add(item.Name,SupportSolid((IModelDoc2)partsByName[item.Name].GetModelDoc2(),pose));
            }
            foreach (var movingPart in moving)
                foreach (var fixedPart in fixedParts)
                {
                    pairs++;
                    if (SupportOverlap(movingPart.Value,fixedPart.Value,movingPart.Key,fixedPart.Key))
                        collisions++;
                }
            if (travel==0)
            {
                var inside=new List<KeyValuePair<string,IBody2>>(moving);
                for (int i=0;i<inside.Count;i++)
                    for (int j=i+1;j<inside.Count;j++)
                    {
                        if (ThreadInterface(inside[i].Key,inside[j].Key))
                            continue;
                        pairs++;
                        if (SupportOverlap(inside[i].Value,inside[j].Value,inside[i].Key,inside[j].Key))
                            collisions++;
                    }
            }
            hits.Add(label,collisions);
        }
        Console.WriteLine("CAD fit pair checks: "+pairs+"; resulting intersections: "+
            new JavaScriptSerializer().Serialize(hits));
        return hits;
    }

    private static bool ThreadInterface(string left,string right)
    {
        return ThreadPair(left,right) || ThreadPair(right,left);
    }

    private static bool ThreadPair(string screw,string part)
    {
        return (screw.StartsWith("CarrierBolt_",StringComparison.Ordinal) && part=="InputCarrier") ||
            (screw=="LowHeadM4" && part=="SupportedInput") ||
            (screw=="HubClamp_1" && part=="OldhamDrivenHub") ||
            (screw=="HubClamp_2" && part=="OldhamDrivingHub");
    }

    private IBody2 SupportSolid(IModelDoc2 model,double[] pose)
    {
        var bodies=((IPartDoc)model).GetBodies2((int)swBodyType_e.swSolidBody,true) as object[];
        if (bodies==null || bodies.Length!=1)
            throw new InvalidOperationException("Expected one solid for "+model.GetTitle());
        var body=(IBody2)((IBody2)bodies[0]).Copy();
        if (!body.ApplyTransform((MathTransform)math.CreateTransform(pose)))
            throw new InvalidOperationException("Could not transform "+model.GetTitle());
        return body;
    }

    private static bool SupportOverlap(IBody2 left,IBody2 right,string leftName,string rightName)
    {
        var a=(double[])left.GetBodyBox();
        var b=(double[])right.GetBodyBox();
        for (int i=0;i<3;i++)
            if (Math.Min(a[i+3],b[i+3])-Math.Max(a[i],b[i])<1e-8)
                return false;
        int error;
        var solids=((IBody2)left.Copy()).Operations2((int)swBodyOperationType_e.SWBODYINTERSECT,right.Copy(),out error)
            as object[];
        if (error==(int)swBodyOperationError_e.swBodyOperationDisjointBodies ||
            error==(int)swBodyOperationError_e.swBodyOperationNoIntersect ||
            error==(int)swBodyOperationError_e.swBodyOperationEmptyBody)
            return false;
        if (error!=0)
            throw new InvalidOperationException("Solid comparison failed for "+leftName+" and "+rightName+": "+error);
        double volume=0;
        if (solids!=null)
            foreach (IBody2 solid in solids)
                volume+=((double[])solid.GetMassProperties(1.0))[3]*1e9;
        if (volume<.001)
            return false;
        Console.WriteLine("Interference "+leftName+" / "+rightName+" ("+volume+" mm^3)");
        return true;
    }
}
