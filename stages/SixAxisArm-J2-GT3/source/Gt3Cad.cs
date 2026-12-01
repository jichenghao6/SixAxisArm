using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class Gt3PackagedLayout : PackagedDriveLayout
{
    public string[] ModifiedInstances { get; set; }
    public string[] BeltCheckIgnore { get; set; }
    public string[][] LegacyJointPairs { get; set; }
    public string[] ExportGeometryParts { get; set; }
    public Dictionary<string, double> ExportPartDensities { get; set; }
}

public partial class ArmCadBuilder
{
    private const string Gt3J2File = "J2_GT3_Packaged_Drive.SLDASM";
    private const string Gt3ArmFile = "SixAxisArm_J2_GT3.SLDASM";
    private const string Gt3Mate = "Input_16T_to_J2_64T";
    private const string Gt3Tune = "Gt3_Temporary_Motion_Test";

    public static void Gt3Layout(string root, string templates, string mode, string refresh)
    {
        var reader = new JavaScriptSerializer { MaxJsonLength = int.MaxValue };
        var layout = reader.Deserialize<Gt3PackagedLayout>(
            File.ReadAllText(Path.Combine(root, "source", "gt3_layout.json")));
        ResolveFilesMap(root, layout.Files);
        ResolveDriveItems(root, layout.WholeArm);
        ResolveDriveItems(root, layout.ToolProbes);
        if (mode != "Verify")
            WithApplication(builder => builder.BuildGt3Layout(root, templates, layout, mode, refresh.Split(',')));
        WithApplication(builder => builder.VerifyGt3Layout(root, layout));
    }

    private void BuildGt3Layout(string root, string templates, Gt3PackagedLayout layout, string mode, string[] refresh)
    {
        foreach (var spec in layout.Parts)
        {
            string path = layout.Files[spec.Name];
            if (File.Exists(path) && Array.IndexOf(refresh, spec.Name) < 0) continue;
            EnsureNotOpen(path);
            var model = NewDocument(Path.Combine(templates, "gb_part.prtdot"));
            int activationError = 0;
            app.ActivateDoc3(model.GetTitle(), false, 0, ref activationError);
            foreach (var shape in spec.Shapes)
            {
                try
                {
                    if (shape.Kind == "Profile") ProfileFeature(model, shape);
                    else if (shape.Kind.StartsWith("Cut", StringComparison.Ordinal)) InputCut(model, shape);
                    else Extrude(model, shape);
                }
                catch (Exception error)
                {
                    throw new InvalidOperationException(spec.Name + " / " + shape.Name + ": " + error.Message, error);
                }
            }
            model.MaterialPropertyValues = new[] { spec.Color[0], spec.Color[1], spec.Color[2], .30, .82, .48, .55, 0.0, 0.0 };
            model.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
            model.ViewZoomtofit2();
            Save(model, path);
            CloseDriveDoc(model);
            Console.WriteLine("Prepared GT3 part " + spec.Name);
        }
        if (mode != "Build") return;
        BuildGt3Assembly(root, templates, layout);
        BuildGt3Arm(root, templates, layout.WholeArm);
    }

    private void BuildGt3Assembly(string root, string templates, Gt3PackagedLayout layout)
    {
        var items = layout.Instances;
        string path = Path.Combine(root, "CAD", Gt3J2File);
        EnsureNotOpen(path);
        shoulderParts.Clear();
        shoulderItems.Clear();
        parts.Clear();
        IModelDoc2 doc = NewDocument(Path.Combine(templates, "gb_assembly.asmdot"));
        IAssemblyDoc asm = (IAssemblyDoc)doc;
        var paths = new string[items.Length];
        var datums = new string[items.Length];
        var poses = new double[16 * items.Length];
        for (int i = 0; i < items.Length; i++)
        {
            paths[i] = layout.Files[items[i].Part];
            datums[i] = "";
            Array.Copy(AsTransform(items[i].Rotation, items[i].Position), 0, poses, 16 * i, 16);
        }
        var placed = asm.AddComponents3(paths, poses, datums) as object[];
        if (placed == null || placed.Length != items.Length)
            throw new InvalidOperationException("GT3 assembly placement did not resolve all components.");
        for (int i = 0; i < items.Length; i++)
        {
            var candidate = (IComponent2)placed[i];
            if (!String.Equals(candidate.GetPathName(), paths[i], StringComparison.OrdinalIgnoreCase))
                throw new InvalidOperationException("Unexpected component " + items[i].Name);
            var model = (IModelDoc2)candidate.GetModelDoc2();
            if (model == null)
                throw new InvalidOperationException("Unresolved component document: " + items[i].Name);
            if (!parts.ContainsKey(items[i].Part))
                parts.Add(items[i].Part, model);
            shoulderParts.Add(items[i].Name, candidate);
            shoulderItems.Add(items[i].Name, items[i]);
        }
        foreach (var item in items)
        {
            IComponent2 placedPart = shoulderParts[item.Name];
            if (item.Role == "Anchor" || !shoulderParts.ContainsKey(item.Parent))
            {
                if (!placedPart.IsFixed())
                {
                    doc.ClearSelection2(true);
                    if (!placedPart.Select4(false, null, false))
                        throw new InvalidOperationException("Could not select anchor.");
                    asm.FixComponent();
                }
            }
            else if (item.Role == "OutputPivot")
                AddPivot(doc, asm, item, 24, 7.5, "RearRetainer", -41);
            else if (item.Role == "IndependentPivot")
                InputShaftPivot(doc, asm);
            else
                AddMount(doc, asm, shoulderParts[item.Parent], placedPart, item.Name);
        }
        if (shoulderParts.ContainsKey("OutputSpindle"))
        {
            FacePair(doc, shoulderParts["SupportedInput"], AxisFace(parts["IndependentInputShaft"], .004),
                shoulderParts["OutputSpindle"], AxisFace(parts["OutputSpindle"], .0075));
            MakeMate(asm, swMateType_e.swMateGEAR, Gt3Mate, 0, 16, 64, true);
        }
        doc.ClearSelection2(true);
        doc.ForceRebuild3(false);
        ConfirmHome(new ShoulderLayout { Instances = items });
        PointShoulderView(doc, new double[] { 1.30, .75, -1.53 });
        doc.NameView("GT3 drive");
        Save(doc, path);
        CloseDriveDoc(doc);
        Console.WriteLine("Saved " + Gt3J2File + " with " + items.Length + " resolved placements.");
    }

    private void BuildGt3Arm(string root, string templates, DriveArmItem[] items)
    {
        string path = Path.Combine(root, "CAD", Gt3ArmFile);
        EnsureNotOpen(path);
        var model = NewDocument(Path.Combine(templates, "gb_assembly.asmdot"));
        var assembly = (IAssemblyDoc)model;
        string[] files = Array.ConvertAll(items, item => item.File);
        string[] datums = Array.ConvertAll(items, item => "");
        var transforms = new double[16 * items.Length];
        for (int i = 0; i < items.Length; i++)
            Array.Copy(items[i].Transform, 0, transforms, 16 * i, 16);
        var added = assembly.AddComponents3(files, transforms, datums) as object[];
        if (added == null || added.Length != items.Length)
            throw new InvalidOperationException("Full arm did not resolve all GT3 input references.");
        for (int i = 0; i < items.Length; i++)
        {
            var component = (IComponent2)added[i];
            if (!DrivePoseMatches(component, items[i]))
                throw new InvalidOperationException("Full arm placement differs: " + items[i].Name);
            if (component.IsFixed()) continue;
            model.ClearSelection2(true);
            if (!component.Select4(false, null, false))
                throw new InvalidOperationException("Could not select " + items[i].Name);
            assembly.FixComponent();
        }
        model.ClearSelection2(true);
        model.ForceRebuild3(false);
        SetDesktopView(model);
        Save(model, path);
        CloseDriveDoc(model);
        Console.WriteLine("Saved " + Gt3ArmFile + " with " + items.Length + " placements.");
    }

    private void VerifyGt3Layout(string root, Gt3PackagedLayout layout)
    {
        var doc = OpenNewOwned(Path.Combine(root, "CAD", Gt3J2File), swDocumentTypes_e.swDocASSEMBLY);
        var assembly = (IAssemblyDoc)doc;
        var members = ResolveSupportParts(root, layout.Instances, (object[])assembly.GetComponents(true),
            name => layout.Files[name]);
        var motion = MeasureGt3Chain(doc, assembly, members);
        int checkedPairs;
        var collisions = CheckGt3Fit(root, layout, members, out checkedPairs);

        var geometryDocs = new Dictionary<string, IModelDoc2>();
        foreach (var item in layout.Instances)
        {
            if (Array.IndexOf(layout.ExportGeometryParts, item.Part) >= 0 && !geometryDocs.ContainsKey(item.Part))
                geometryDocs[item.Part] = (IModelDoc2)members[item.Name].GetModelDoc2();
        }
        massProperties.Clear();
        foreach (var partName in layout.ExportGeometryParts)
        {
            IModelDoc2 partDoc = geometryDocs[partName];
            ExportDriveMesh(root, partName, (IPartDoc)partDoc);
            RecordMass(partDoc, new LinkSpec { Name = partName, Density = layout.ExportPartDensities[partName] });
        }
        string output = Path.Combine(root, "output");
        File.WriteAllText(Path.Combine(output, "gt3_cad_mass.json"),
            new JavaScriptSerializer().Serialize(massProperties));

        PointShoulderView(doc, new[] { 1.27, .75, -1.5 });
        ShoulderPreview(doc, Path.Combine(output, "j2-gt3-drive.png"));
        CloseDriveDoc(doc);

        var arm = OpenNewOwned(Path.Combine(root, "CAD", Gt3ArmFile), swDocumentTypes_e.swDocASSEMBLY);
        var placements = new List<object>((object[])((IAssemblyDoc)arm).GetComponents(true));
        if (placements.Count != layout.WholeArm.Length)
            throw new InvalidOperationException("Unexpected full-arm placement count after reopen.");
        foreach (var item in layout.WholeArm)
        {
            int index = placements.FindIndex(part => DrivePoseMatches((IComponent2)part, item));
            if (index < 0) throw new InvalidOperationException("Unresolved full-arm part " + item.Name);
            placements.RemoveAt(index);
        }
        arm.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
        SetDesktopView(arm);
        arm.GraphicsRedraw2();
        ShoulderPreview(arm, Path.Combine(output, "six-axis-gt3-arm.png"));
        CloseDriveDoc(arm);

        var notes = new
        {
            ShoulderInstances = members.Count,
            WholeArmPlacements = layout.WholeArm.Length,
            BeltSpec = "Gates 231-3MGT3-9 (16T:64T, 77T, 9 mm)",
            CenterDistanceMm = layout.DriverCenterMm,
            MotionColumns = new[] { "MGL output", "Independent shaft", "16T", "64T (Spindle)", "64T (Pulley)" },
            MotionDegrees = motion,
            CheckedPairs = checkedPairs,
            Overlaps = collisions,
            ServicePullbackMm = layout.RemovalStepsMm,
            FitScope = "Native solids; checks TimingBelt against all non-pulley parts including standoffs, frame, motor plate and J1 disk; skips nominal belt tooth overlap on 16T/64T pulleys, declared thread engagements, and the legacy StationaryFrame/YawFoot lap joint."
        };
        File.WriteAllText(Path.Combine(output, "gt3_native_verification.json"),
            new JavaScriptSerializer().Serialize(notes));
        foreach (var scenario in collisions)
            if (scenario.Value > 0)
                throw new InvalidOperationException("GT3 native overlap in " + scenario.Key + ": " + scenario.Value);
        Console.WriteLine("Reopened J2 GT3 (" + members.Count + " instances) and full arm (" + layout.WholeArm.Length + " placements) with 0 overlaps.");
    }

    private double[][] MeasureGt3Chain(IModelDoc2 doc, IAssemblyDoc asm, Dictionary<string, IComponent2> partsByName)
    {
        IComponent2 gauge = partsByName["ReducerOutputGauge"];
        IComponent2 input = partsByName["SupportedInput"];
        IComponent2 driver = partsByName["KeyedDriver16T"];
        IComponent2 output = partsByName["OutputSpindle"];
        IComponent2 driven = partsByName["DrivenPulley"];
        var relation = (IFeature)asm.FeatureByName(Gt3Mate);
        if (relation == null || relation.IsSuppressed())
            throw new InvalidOperationException("No live 16:64 ratio in the reopened GT3 assembly.");
        var drive = AddDriveAngle(doc, asm, partsByName["StationaryFrame"], gauge, Gt3Tune);
        var results = new List<double[]>();
        try
        {
            var chain = new[] { gauge, input, driver, output, driven };
            double[] zero = Array.ConvertAll(chain, AngularPosition);
            foreach (double angle in new[] { 50.0, 130.0 })
            {
                SetDriveAngle(drive, angle);
                doc.ForceRebuild3(false);
                var sample = new double[chain.Length];
                for (int i = 0; i < chain.Length; i++) sample[i] = (AngularPosition(chain[i]) - zero[i]) / Radians;
                if (Math.Abs(Math.Abs(sample[0]) - 40) > .025 ||
                    Math.Abs(sample[1] - sample[0]) > .025 ||
                    Math.Abs(sample[2] - sample[0]) > .025 ||
                    Math.Abs(sample[3] - sample[0] / 4) > .025 ||
                    Math.Abs(sample[4] - sample[0] / 4) > .025)
                    throw new InvalidOperationException("Incorrect GT3 16:64 motion: " + String.Join(", ", sample));
                Console.WriteLine("Gauge, shaft, 16T, spindle and 64T rotations: " + String.Join(", ", sample));
                results.Add(sample);
                SetDriveAngle(drive, 90);
                doc.ForceRebuild3(false);
            }
        }
        finally { RemoveBeltTestDriver(doc, asm, Gt3Tune); }
        return results.ToArray();
    }

    private Dictionary<string, int> CheckGt3Fit(string root, Gt3PackagedLayout layout,
        Dictionary<string, IComponent2> members, out int pairCount)
    {
        pairCount = 0;
        var report = new Dictionary<string, int>();
        var oldSolid = new Dictionary<string, IBody2>();
        string yawFile = Array.Find(layout.WholeArm, item => item.Name == "J1 mounting disk").File;
        var yaw = (IModelDoc2)app.GetOpenDocumentByName(yawFile) ?? OpenNewOwned(yawFile, swDocumentTypes_e.swDocPART);
        oldSolid.Add("J1RelievedMountDisk", SupportSolid(yaw,
            AsTransform(new[] { 1.0, 0, 0, 0, 0, 1, 0, -1, 0 }, new[] { 0.0, .083, -.025 })));
        foreach (var item in layout.Instances)
            oldSolid.Add(item.Name, LayoutSolid(item, members, 0, 0));

        var affected = new HashSet<string>(layout.AddedFit);
        foreach (var name in layout.ModifiedInstances) affected.Add(name);

        foreach (double travel in new[] { 0.0, -layout.SlotTravelMm, layout.SlotTravelMm })
        {
            var solids = new Dictionary<string, IBody2>(oldSolid);
            if (travel != 0)
                foreach (var item in layout.Instances)
                    if (Array.IndexOf(layout.Slide, item.Name) >= 0)
                        solids[item.Name] = LayoutSolid(item, members, travel, 0);
            string label = travel == 0 ? "Nominal" : travel < 0 ? "SlideMinus" : "SlidePlus";
            int hits = 0;
            var entries = new List<string>(solids.Keys);
            for (int i = 0; i < entries.Count; i++)
                for (int j = i + 1; j < entries.Count; j++)
                {
                    string a = entries[i], b = entries[j];
                    if (!affected.Contains(a) && !affected.Contains(b)) continue;
                    if (DriveThreadPair(layout, a, b)) continue;
                    if (Gt3BeltPulleyPair(layout, a, b)) continue;
                    if (LegacyJointPair(layout, a, b)) continue;
                    if (travel != 0 && (Array.IndexOf(layout.Slide, a) >= 0) == (Array.IndexOf(layout.Slide, b) >= 0))
                        continue;
                    pairCount++;
                    if (SupportOverlap(solids[a], solids[b], a, b)) hits++;
                }
            report.Add(label, hits);
        }

        foreach (double step in layout.RemovalStepsMm)
        {
            int hits = 0;
            foreach (var item in layout.Instances)
            {
                if (Array.IndexOf(layout.RemovedWithDrive, item.Name) < 0) continue;
                var moving = LayoutSolid(item, members, 0, -step);
                foreach (var stay in oldSolid)
                {
                    if (Array.IndexOf(layout.RemovedWithDrive, stay.Key) >= 0 ||
                        Array.IndexOf(layout.ServiceSkips, stay.Key) >= 0) continue;
                    pairCount++;
                    if (SupportOverlap(moving, stay.Value, item.Name, stay.Key)) hits++;
                }
            }
            report.Add("Withdrawal" + step.ToString("0", CultureInfo.InvariantCulture) + "mm", hits);
        }

        int toolHits = 0;
        foreach (var tool in layout.ToolProbes)
        {
            var model = (IModelDoc2)app.GetOpenDocumentByName(tool.File)
                ?? OpenNewOwned(tool.File, swDocumentTypes_e.swDocPART);
            var probe = SupportSolid(model, tool.Transform);
            foreach (var part in oldSolid)
            {
                pairCount++;
                if (SupportOverlap(probe, part.Value, tool.Name, part.Key)) toolHits++;
            }
        }
        report.Add("ToolAccess", toolHits);
        Console.WriteLine("Native GT3 fit: " + new JavaScriptSerializer().Serialize(report));
        return report;
    }

    private static bool Gt3BeltPulleyPair(Gt3PackagedLayout layout, string a, string b)
    {
        if (a == "TimingBelt" && Array.IndexOf(layout.BeltCheckIgnore, b) >= 0) return true;
        if (b == "TimingBelt" && Array.IndexOf(layout.BeltCheckIgnore, a) >= 0) return true;
        return false;
    }

    private static bool LegacyJointPair(Gt3PackagedLayout layout, string a, string b)
    {
        if (layout.LegacyJointPairs == null) return false;
        foreach (var pair in layout.LegacyJointPairs)
            if ((a == pair[0] && b == pair[1]) || (a == pair[1] && b == pair[0])) return true;
        return false;
    }
}
