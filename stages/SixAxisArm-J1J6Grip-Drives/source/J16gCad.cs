using System;
using System.Collections.Generic;
using System.IO;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class J16gItem : ShoulderItem
{
    public string Group { get; set; }
    public bool IncludeInDrive { get; set; }
}

public class J16gSubassembly
{
    public string File { get; set; }
    public J16gItem[] Instances { get; set; }
}

public class J16gWorldCheck
{
    public string Name { get; set; }
    public string Part { get; set; }
    public double[] Transform { get; set; }
}

public class J16gLayoutData
{
    public ShoulderPart[] Parts { get; set; }
    public Dictionary<string, string> Files { get; set; }
    public J16gSubassembly[] Subassemblies { get; set; }
    public DriveArmItem[] WholeArm { get; set; }
    public J16gWorldCheck[] WorldChecks { get; set; }
    public string[][] ThreadPairs { get; set; }
    public string[] ExportGeometryParts { get; set; }
    public Dictionary<string, double> ExportPartDensities { get; set; }
}

public partial class ArmCadBuilder
{
    private const string J16gArmFile = "SixAxisArm_AllDrives.SLDASM";

    public static void J16gLayout(string root, string templates, string mode, string refresh)
    {
        var reader = new JavaScriptSerializer { MaxJsonLength = int.MaxValue };
        var layout = reader.Deserialize<J16gLayoutData>(
            File.ReadAllText(Path.Combine(root, "source", "j16g_layout.json")));
        ResolveFilesMap(root, layout.Files);
        ResolveDriveItems(root, layout.WholeArm);
        if (mode != "Verify")
            WithApplication(builder => builder.BuildJ16gLayout(root, templates, layout, mode, refresh.Split(',')));
        WithApplication(builder => builder.VerifyJ16gLayout(root, layout));
    }

    private void BuildJ16gLayout(string root, string templates, J16gLayoutData layout, string mode, string[] refresh)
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
            Console.WriteLine("Prepared J16G part " + spec.Name);
        }
        if (mode != "Build") return;

        foreach (var sub in layout.Subassemblies)
            BuildJ16gSubassembly(root, templates, layout, sub);
        BuildJ16gWholeArm(root, templates, layout.WholeArm);
    }

    private void BuildJ16gSubassembly(string root, string templates, J16gLayoutData layout, J16gSubassembly sub)
    {
        string path = Path.Combine(root, "CAD", sub.File);
        EnsureNotOpen(path);
        var items = sub.Instances;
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
            throw new InvalidOperationException(sub.File + " placement did not resolve all components.");
        var map = new Dictionary<string, IComponent2>();
        for (int i = 0; i < items.Length; i++)
        {
            var candidate = (IComponent2)placed[i];
            if (candidate.GetModelDoc2() == null)
                throw new InvalidOperationException("Unresolved component in " + sub.File + ": " + items[i].Name);
            map.Add(items[i].Name, candidate);
        }
        foreach (var item in items)
        {
            IComponent2 c = map[item.Name];
            if (item.Role == "Anchor" || string.IsNullOrEmpty(item.Parent))
            {
                if (!c.IsFixed())
                {
                    doc.ClearSelection2(true);
                    c.Select4(false, null, false);
                    asm.FixComponent();
                }
            }
            else
            {
                AddMount(doc, asm, map[item.Parent], c, item.Name);
            }
        }
        doc.ClearSelection2(true);
        doc.ForceRebuild3(false);
        SetDesktopView(doc);
        Save(doc, path);
        CloseDriveDoc(doc);
        Console.WriteLine("Saved " + sub.File + " with " + items.Length + " resolved placements.");
    }

    private void BuildJ16gWholeArm(string root, string templates, DriveArmItem[] items)
    {
        string path = Path.Combine(root, "CAD", J16gArmFile);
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
            throw new InvalidOperationException("Full arm did not resolve all AllDrives placements.");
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
        Console.WriteLine("Saved " + J16gArmFile + " with " + items.Length + " placements.");
    }

    private void VerifyJ16gLayout(string root, J16gLayoutData layout)
    {
        string output = Path.Combine(root, "output");
        var partDocs = new Dictionary<string, IModelDoc2>();
        massProperties.Clear();

        var worldSolids = new Dictionary<string, IBody2>();
        var worldChecksByPart = new Dictionary<string, List<J16gWorldCheck>>();
        foreach (var chk in layout.WorldChecks)
        {
            if (!worldChecksByPart.ContainsKey(chk.Part))
                worldChecksByPart[chk.Part] = new List<J16gWorldCheck>();
            worldChecksByPart[chk.Part].Add(chk);
        }

        foreach (var partName in layout.ExportGeometryParts)
        {
            string pPath = layout.Files[partName];
            IModelDoc2 doc = (IModelDoc2)app.GetOpenDocumentByName(pPath) ?? OpenNewOwned(pPath, swDocumentTypes_e.swDocPART);
            ExportDriveMesh(root, partName, (IPartDoc)doc);
            RecordMass(doc, new LinkSpec { Name = partName, Density = layout.ExportPartDensities[partName] });
            if (worldChecksByPart.ContainsKey(partName))
                foreach (var chk in worldChecksByPart[partName])
                    worldSolids[chk.Name] = SupportSolid(doc, chk.Transform);
            CloseDriveDoc(doc);
        }
        Console.WriteLine("Extracted " + worldSolids.Count + " J16G world solids and masses.");
        File.WriteAllText(Path.Combine(output, "j16g_cad_mass.json"),
            new JavaScriptSerializer().Serialize(massProperties));

        foreach (var sub in layout.Subassemblies)
        {
            string pngName = sub.File.StartsWith("J1_") ? "j1-base-drive.png"
                : (sub.File.StartsWith("J6_") ? "j6-wrist-drive.png" : "gripper-leadscrew-drive.png");
            string pngPath = Path.Combine(output, pngName);
            var subDoc = OpenNewOwned(Path.Combine(root, "CAD", sub.File), swDocumentTypes_e.swDocASSEMBLY);
            var asm = (IAssemblyDoc)subDoc;
            var children = (object[])asm.GetComponents(true);
            if (children == null || children.Length != sub.Instances.Length)
                throw new InvalidOperationException("Unexpected count in " + sub.File);
            ResolveSupportParts(root, sub.Instances, children, name => layout.Files[name]);
            if (!File.Exists(pngPath))
            {
                subDoc.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
                SetDesktopView(subDoc);
                subDoc.GraphicsRedraw2();
                ShoulderPreview(subDoc, pngPath);
            }
            CloseDriveDoc(subDoc);
        }
        Console.WriteLine("Verified 3 subassemblies.");

        var armDoc = OpenNewOwned(Path.Combine(root, "CAD", J16gArmFile), swDocumentTypes_e.swDocASSEMBLY);
        var placements = new List<object>((object[])((IAssemblyDoc)armDoc).GetComponents(true));
        if (placements.Count != layout.WholeArm.Length)
            throw new InvalidOperationException("Unexpected full-arm placement count after reopen.");
        foreach (var item in layout.WholeArm)
        {
            int index = placements.FindIndex(part => DrivePoseMatches((IComponent2)part, item));
            if (index < 0) throw new InvalidOperationException("Unresolved full-arm part " + item.Name);
            placements.RemoveAt(index);
        }
        string armPngPath = Path.Combine(output, "six-axis-all-drives.png");
        if (!File.Exists(armPngPath))
        {
            armDoc.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
            SetDesktopView(armDoc);
            armDoc.GraphicsRedraw2();
            ShoulderPreview(armDoc, armPngPath);
        }
        CloseDriveDoc(armDoc);
        Console.WriteLine("Verified WholeArm (" + layout.WholeArm.Length + " placements).");

        // Neighbor solids grouped by File and closed immediately to keep SolidWorks memory low
        var neighborSolids = new Dictionary<string, IBody2>();
        string[] neighborNames = {
            "YawDustSeal", "FootWasher1", "FootWasher2", "FootWasher3", "FootWasher4",
            "FootAnchor1", "FootAnchor2", "FootAnchor3", "FootAnchor4",
            "WristCover", "WristPlug", "WristScrew1", "WristScrew2", "WristScrew3", "WristScrew4",
            "LeftRailCheek", "RightRailCheek", "UpperGuideRod", "LowerGuideRod",
            "JawLeft", "JawRight", "LeftJawArm", "RightJawArm",
            "LeftStop1", "LeftStop2", "RightStop1", "RightStop2"
        };
        var neighborsByFile = new Dictionary<string, List<DriveArmItem>>(StringComparer.OrdinalIgnoreCase);
        foreach (string nName in neighborNames)
        {
            var armItem = Array.Find(layout.WholeArm, w => w.Name == nName);
            if (armItem == null) throw new InvalidOperationException("Missing neighbor " + nName);
            if (!neighborsByFile.ContainsKey(armItem.File))
                neighborsByFile[armItem.File] = new List<DriveArmItem>();
            neighborsByFile[armItem.File].Add(armItem);
        }
        foreach (var kv in neighborsByFile)
        {
            var nDoc = (IModelDoc2)app.GetOpenDocumentByName(kv.Key) ?? OpenNewOwned(kv.Key, swDocumentTypes_e.swDocPART);
            foreach (var item in kv.Value)
                neighborSolids[item.Name] = SupportSolid(nDoc, item.Transform);
            CloseDriveDoc(nDoc);
        }

        // Also check J5_OutputCoupler & GT3_StationaryFrame
        string stagesRoot = Directory.GetParent(root).FullName;
        string j5CoupPath = Path.Combine(stagesRoot, "SixAxisArm-J3J4J5-Drives", "CAD", "J345_J5_OutputCoupler.SLDPRT");
        var j5CoupDoc = (IModelDoc2)app.GetOpenDocumentByName(j5CoupPath) ?? OpenNewOwned(j5CoupPath, swDocumentTypes_e.swDocPART);
        neighborSolids["J5_OutputCoupler"] = SupportSolid(j5CoupDoc, AsTransform(new[] { 1.0, 0, 0, 0, 1, 0, 0, 0, 1 }, new[] { 0.188, 0.07745, 0.295 }));
        CloseDriveDoc(j5CoupDoc);

        string gt3StationaryPath = Path.Combine(stagesRoot, "SixAxisArm-J2-GT3", "CAD", "GT3_GT3_StationaryFrame.SLDPRT");
        var gt3StationaryDoc = (IModelDoc2)app.GetOpenDocumentByName(gt3StationaryPath) ?? OpenNewOwned(gt3StationaryPath, swDocumentTypes_e.swDocPART);
        neighborSolids["GT3_StationaryFrame"] = SupportSolid(gt3StationaryDoc, AsTransform(new[] { 1.0, 0, 0, 0, 0, -1, 0, 1, 0 }, new[] { 0.0, 0.025, 0.125 }));
        CloseDriveDoc(gt3StationaryDoc);
        Console.WriteLine("Extracted " + neighborSolids.Count + " neighbor solids; running overlap checks...");

        int pairCount = 0;
        int internalHits = 0;
        var internalList = new List<string>(worldSolids.Keys);
        for (int i = 0; i < internalList.Count; i++)
        {
            for (int j = i + 1; j < internalList.Count; j++)
            {
                string a = internalList[i], b = internalList[j];
                if (J16gThreadPair(layout, a, b)) continue;
                pairCount++;
                if (SupportOverlap(worldSolids[a], worldSolids[b], a, b)) internalHits++;
            }
        }
        int neighborHits = 0;
        foreach (var kvA in worldSolids)
        {
            foreach (var kvB in neighborSolids)
            {
                if (J16gThreadPair(layout, kvA.Key, kvB.Key)) continue;
                pairCount++;
                if (SupportOverlap(kvA.Value, kvB.Value, kvA.Key, kvB.Key)) neighborHits++;
            }
        }

        var report = new
        {
            NewNativeParts = layout.Parts.Length,
            Subassemblies = layout.Subassemblies.Length,
            WholeArmPlacements = layout.WholeArm.Length,
            CheckedPairs = pairCount,
            Overlaps = new { J16gInternal = internalHits, HostAndNeighbor = neighborHits },
            FitScope = "Native SolidWorks 2024 solids in world home pose across all J1/J6/Gripper drive components, Base_J1Housing, WristPitch_J6Housing, ToolCarrier_J6Yoke, YawDustSeal, FootWasher/FootAnchor 1..4, GT3_StationaryFrame, J5_OutputCoupler, WristCover/Plug/Screws 1..4, Left/RightRailCheek, Upper/LowerGuideRod, JawLeft/Right, Left/RightJawArm, and Left/RightStop1..2; skips declared M2/M3 thread engagements in ThreadPairs."
        };
        File.WriteAllText(Path.Combine(output, "j16g_native_verification.json"),
            new JavaScriptSerializer().Serialize(report));
        if (internalHits > 0 || neighborHits > 0)
            throw new InvalidOperationException("J16g native solid overlap detected: internal=" + internalHits + ", neighbor=" + neighborHits);
        Console.WriteLine("Verified J16G native CAD: " + pairCount + " solid pairs checked, 0 overlaps.");
    }

    private static bool J16gThreadPair(J16gLayoutData layout, string a, string b)
    {
        if (layout.ThreadPairs == null) return false;
        foreach (var pair in layout.ThreadPairs)
            if ((a == pair[0] && b == pair[1]) || (a == pair[1] && b == pair[0])) return true;
        return false;
    }
}
