using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public partial class ArmCadBuilder
{
    private void CheckBeltKinematics(string root, string mode)
    {
        string path = Path.Combine(root, "CAD", ShoulderFile);
        EnsureNotOpen(path);
        var doc = OpenNewOwned(path, swDocumentTypes_e.swDocASSEMBLY);
        var assembly = (IAssemblyDoc)doc;
        var members = new Dictionary<string, IComponent2>();
        foreach (IComponent2 item in (object[])assembly.GetComponents(true))
            members[Path.GetFileNameWithoutExtension(item.GetPathName())] = item;
        var input = members["J2_GearmotorSpindle"];
        var output = members["J2_OutputSpindle"];
        var station = members["J2_StationaryFrame"];
        var driver = members["J2_DriverPulley"];
        var gear = (IFeature)assembly.FeatureByName("Open_belt_15T_to_60T");
        var belt = (IFeature)assembly.FeatureByName("Synchronous_belt_constraint");
        if (mode != "BeltDiagnostic")
        {
            ValidateAndRepairBelt(root,path,doc,assembly,station,input,output,gear,belt,mode=="BeltRepair");
            return;
        }

        double[] homeIn = (double[])input.Transform2.ArrayData;
        double[] homeOut = (double[])output.Transform2.ArrayData;
        foreach (IFeature relation in new IFeature[] {belt,gear})
        {
            if (relation == null)
                continue;
            RestoreBeltHome(doc, input, output, homeIn, homeOut, gear, belt);
            ToggleBeltFeature(relation, true);
            doc.ForceRebuild3(false);
            ReportBeltFeature(relation);
            var definition = relation.GetDefinition() as IBeltChainFeatureData;
            if (definition != null)
            {
                Console.WriteLine("Native belt engaged = " + definition.EngageBelt +
                    ", length = " + definition.BeltLength);
                DumpBeltChildren(relation);
            }
            foreach (short dragMode in new short[] {1,2})
            {
                RestoreBeltHome(doc, input, output, homeIn, homeOut, gear, belt);
                ToggleBeltFeature(relation, true);
                doc.ForceRebuild3(false);
                double a = AngularPosition(input), b = AngularPosition(output);
                try
                {
                    int accepted = TrialRotation(doc, driver, dragMode);
                    doc.ForceRebuild3(false);
                    LogBeltAngles(relation.Name + " drag mode " + dragMode + " (" + accepted + ")",input,output,a,b);
                }
                catch (Exception problem) { Console.WriteLine("Drag trial: " + problem.Message); }
            }
        }
        RestoreBeltHome(doc, input, output, homeIn, homeOut, gear, belt);
        var angleRelation=belt??gear;
        ToggleBeltFeature(angleRelation, true);
        try
        {
            var angle = AddDriveAngle(doc, assembly, station, input, "J2_InputAngle_Test");
            double a = AngularPosition(input), b = AngularPosition(output);
            SetDriveAngle(angle, 120);
            doc.ForceRebuild3(false);
            LogBeltAngles("Transmission plus driving angle", input, output, a, b);
        }
        catch (Exception problem) { Console.WriteLine("Driving angle trial: " + problem.Message); }
        // The probe deliberately does not save the assembly.
    }

    private static void ReportBeltFeature(IFeature feature)
    {
        Console.WriteLine(feature.Name + " " + feature.GetTypeName2() +
            ", suppressed = " + feature.IsSuppressed() + ", feature errors = " + feature.GetErrorCode());
        var mate = feature.GetSpecificFeature2() as IMate2;
        if (mate == null)
            return;
        for (int i=0;i<mate.GetMateEntityCount();i++)
        {
            var component = mate.MateEntity(i).ReferenceComponent as IComponent2;
            Console.WriteLine("  mate entity " + i + " " + (component==null?"(assembly)":component.Name2));
        }
    }

    private static void DumpBeltChildren(IFeature feature)
    {
        for (var child=(IFeature)feature.GetFirstSubFeature();child!=null;child=(IFeature)child.GetNextSubFeature())
        {
            ReportBeltFeature(child);
            DumpBeltChildren(child);
        }
    }

    private static void ToggleBeltFeature(IFeature feature, bool active)
    {
        if (feature!=null && feature.IsSuppressed()==active)
            SetFeatureState(feature,active);
    }

    private void RestoreBeltHome(IModelDoc2 doc, IComponent2 input, IComponent2 output,
        double[] homeIn, double[] homeOut, IFeature gear, IFeature belt)
    {
        ToggleBeltFeature(gear,false);
        ToggleBeltFeature(belt,false);
        input.SetTransformAndSolve2((MathTransform)math.CreateTransform(homeIn));
        output.SetTransformAndSolve2((MathTransform)math.CreateTransform(homeOut));
        doc.ForceRebuild3(false);
    }

    private int TrialRotation(IModelDoc2 doc, IComponent2 driver, short mode)
    {
        var op = (IDragOperator)((IAssemblyDoc)doc).GetDragOperator();
        double[] pose = (double[])driver.Transform2.ArrayData;
        var center = (MathPoint)math.CreatePoint(new double[] {pose[9],pose[10],pose[11]});
        var axis = (MathVector)math.CreateVector(new double[] {0,0,1});
        var step = (MathTransform)math.CreateTransformRotateAxis(center,axis,2*Radians);
        op.CollisionDetectionEnabled=false;
        op.TransformType=1;
        op.DragMode=mode;
        op.UseAbsoluteTransform=false;
        if (!op.AddComponent(driver,false) || !op.BeginDrag())
            throw new InvalidOperationException("Could not start drag.");
        int count=0;
        try { while (count<5 && op.DragAsUI(step)) count++; }
        finally { op.EndDrag(); }
        return count;
    }

    private static void LogBeltAngles(string label, IComponent2 input, IComponent2 output, double a, double b)
    {
        Console.WriteLine(label + ": " + ((AngularPosition(input)-a)/Radians).ToString("F4",CultureInfo.InvariantCulture) +
            " -> " + ((AngularPosition(output)-b)/Radians).ToString("F4",CultureInfo.InvariantCulture) + " degrees");
    }

    private static IDimension AddDriveAngle(IModelDoc2 doc, IAssemblyDoc assembly,
        IComponent2 station, IComponent2 rotor, string name)
    {
        IFeature stationaryPlane=FindPlane((IModelDoc2)station.GetModelDoc2(),1);
        IFeature rotorPlane=FindPlane((IModelDoc2)rotor.GetModelDoc2(),0);
        var stationaryContext=(IFeature)station.FeatureByName(stationaryPlane.Name);
        var rotorContext=(IFeature)rotor.FeatureByName(rotorPlane.Name);
        doc.ClearSelection2(true);
        if (stationaryContext==null || rotorContext==null ||
            !stationaryContext.Select2(false,0) || !rotorContext.Select2(true,0))
            throw new InvalidOperationException("Could not select the two meridian planes.");
        int error;
        var mate=assembly.AddMate5((int)swMateType_e.swMateANGLE,(int)swMateAlign_e.swMateAlignCLOSEST,false,
            0,0,0,0,0,Math.PI/2,0,0,false,false,0,out error);
        if (mate==null || error!=(int)swAddMateError_e.swAddMateError_NoError)
            throw new InvalidOperationException("Angle mate rejected with status " + error);
        var feature=(IFeature)mate;
        feature.Name=name;
        var display=(IDisplayDimension)feature.GetFirstDisplayDimension();
        return (IDimension)display.GetDimension2(0);
    }

    private static void SetDriveAngle(IDimension dimension, double degrees)
    {
        int status=dimension.SetSystemValue3(degrees*Radians,(int)swSetValueInConfiguration_e.swSetValue_InThisConfiguration,null);
        Console.WriteLine(dimension.FullName + " set " + degrees + " deg; status " + status);
    }

    private void ValidateAndRepairBelt(string root, string path, IModelDoc2 doc, IAssemblyDoc assembly,
        IComponent2 station, IComponent2 input, IComponent2 output, IFeature gear, IFeature belt, bool repair)
    {
        bool beltActive=belt!=null && !belt.IsSuppressed();
        bool gearActive=gear!=null && !gear.IsSuppressed();
        var candidates=new List<IFeature>();
        if (repair)
        {
            if (belt!=null) candidates.Add(belt);
            if (gear!=null) candidates.Add(gear);
        }
        else
        {
            if (beltActive) candidates.Add(belt);
            if (gearActive) candidates.Add(gear);
            if (candidates.Count!=1)
                throw new InvalidOperationException("The saved model must have exactly one active transmission relation.");
        }

        double[] homeIn=(double[])input.Transform2.ArrayData;
        double[] homeOut=(double[])output.Transform2.ArrayData;
        RestoreBeltHome(doc,input,output,homeIn,homeOut,gear,belt);
        if (!CheckFreeSpindle(input) || !CheckFreeSpindle(output))
            throw new InvalidOperationException("Both spindles must rotate freely before coupling them.");
        foreach (var current in candidates)
        {
            RestoreBeltHome(doc,input,output,homeIn,homeOut,gear,belt);
            ToggleBeltFeature(current,true);
            doc.ForceRebuild3(false);
            if (repair && current==belt)
                RefreshBeltDiameters(doc,belt);
            var gearData=current.GetDefinition() as IGearMateFeatureData;
            if (gearData!=null)
                Console.WriteLine("Explicit gear relation " + gearData.GearRatioNumerator + ":" +
                    gearData.GearRatioDenominator + " reverse=" + gearData.Reverse);

            const string driveName="J2_Belt_Validation_Driver";
            var drive=AddDriveAngle(doc,assembly,station,input,driveName);
            doc.ForceRebuild3(false);
            double startIn=AngularPosition(input), startOut=AngularPosition(output);
            var forward=MeasureDrivenAngle(doc,drive,input,output,startIn,startOut,50);
            SetDriveAngle(drive,90);
            doc.ForceRebuild3(false);
            var backward=MeasureDrivenAngle(doc,drive,input,output,startIn,startOut,130);
            SetDriveAngle(drive,90);
            doc.ForceRebuild3(false);
            if (!ValidBeltSamples(forward,backward) && repair && gearData!=null &&
                Math.Abs(Math.Abs(forward[1])-10)<.02 && Math.Abs(forward[1]+.25*forward[0])<.02)
            {
                gearData.Reverse=!gearData.Reverse;
                if (!current.ModifyDefinition(gearData,doc,null))
                    throw new InvalidOperationException("Could not reverse the explicit gear relation.");
                doc.ForceRebuild3(false);
                startIn=AngularPosition(input);
                startOut=AngularPosition(output);
                forward=MeasureDrivenAngle(doc,drive,input,output,startIn,startOut,50);
                SetDriveAngle(drive,90);
                doc.ForceRebuild3(false);
                backward=MeasureDrivenAngle(doc,drive,input,output,startIn,startOut,130);
                SetDriveAngle(drive,90);
                doc.ForceRebuild3(false);
            }

            if (ValidBeltSamples(forward,backward))
            {
                double positiveInput=forward[0]>0?forward[0]:backward[0];
                double positiveOutput=forward[0]>0?forward[1]:backward[1];
                Console.WriteLine("PASS " + current.Name + "; measured ratio " +
                    (positiveInput/positiveOutput).ToString("F6",CultureInfo.InvariantCulture));
                if (repair)
                {
                    RemoveBeltTestDriver(doc,assembly,driveName);
                    doc.ForceRebuild3(false);
                    if (Math.Abs(AngularPosition(input)-Math.Atan2(homeIn[1],homeIn[0]))>1e-4 ||
                        Math.Abs(AngularPosition(output)-Math.Atan2(homeOut[1],homeOut[0]))>1e-4)
                        throw new InvalidOperationException("Shafts did not return to the saved neutral position.");
                    Save(doc,path);
                    var result=new ShoulderResult {
                        Components=assembly.GetComponentCount(true), PartDesigns=GetShoulderLayout(root).Parts.Length,
                        InputDegrees=positiveInput, OutputDegrees=positiveOutput,
                        BeltRatio=positiveInput/positiveOutput, MotionVerified=true, IndependentSpindlesVerified=true,
                        MotionNote=current.Name + ": verified both directions with a temporary SolidWorks driving angle."
                    };
                    string report=new System.Web.Script.Serialization.JavaScriptSerializer().Serialize(result);
                    File.WriteAllText(Path.Combine(root,"output","CAD_verification.json"),report);
                }
                return;
            }
            RemoveBeltTestDriver(doc,assembly,driveName);
        }
        throw new InvalidOperationException("The CAD measured both shafts, but the active relation did not pass 4:1.");
    }

    private static double[] MeasureDrivenAngle(IModelDoc2 doc,IDimension drive,IComponent2 input,
        IComponent2 output,double zeroIn,double zeroOut,double degrees)
    {
        SetDriveAngle(drive,degrees);
        doc.ForceRebuild3(false);
        double a=(AngularPosition(input)-zeroIn)/Radians;
        double b=(AngularPosition(output)-zeroOut)/Radians;
        Console.WriteLine("Measured CAD motion: " + a.ToString("F5",CultureInfo.InvariantCulture) + " -> " +
            b.ToString("F5",CultureInfo.InvariantCulture) + " degrees");
        return new double[] {a,b};
    }

    private static bool ValidBeltSamples(double[] forward,double[] backward)
    {
        return forward[0]*backward[0]<0 && Math.Abs(Math.Abs(forward[0])-40)<.02 &&
            Math.Abs(Math.Abs(backward[0])-40)<.02 &&
            Math.Abs(forward[1]-.25*forward[0])<.02 && Math.Abs(backward[1]-.25*backward[0])<.02;
    }

    private static void RemoveBeltTestDriver(IModelDoc2 doc,IAssemblyDoc assembly,string name)
    {
        var temporary=(IFeature)assembly.FeatureByName(name);
        doc.ClearSelection2(true);
        if (temporary==null || !temporary.Select2(false,0) || !doc.Extension.DeleteSelection2(0))
            throw new InvalidOperationException("Could not remove the temporary angular driver.");
    }

    private static void RefreshBeltDiameters(IModelDoc2 doc,IFeature belt)
    {
        var data=(IBeltChainFeatureData)belt.GetDefinition();
        if (!data.AccessSelections(doc,null))
        {
            Console.WriteLine("The native belt selection roll-back could not be opened.");
            return;
        }
        bool committed=false;
        try
        {
            var refs=(Array)data.PulleyComponents;
            var diameters=(double[])data.PulleyDiameters;
            Console.WriteLine("Saved belt diameter entries: " + string.Join(", ",diameters));
            if (refs.Length!=2)
                return;
            bool first=data.ModifyMemberParameters(refs.GetValue(0),15*.003/Math.PI,false);
            bool second=data.ModifyMemberParameters(refs.GetValue(1),60*.003/Math.PI,false);
            data.EngageBelt=true;
            Console.WriteLine("Set explicit pitch diameters: " + first + ", " + second);
            if (first && second)
            {
                committed=belt.ModifyDefinition(data,doc,null);
                Console.WriteLine("Committed pitch diameters: " + committed);
            }
        }
        finally
        {
            if (!committed)
                data.ReleaseSelectionAccess();
        }
        doc.ForceRebuild3(false);
    }
}
