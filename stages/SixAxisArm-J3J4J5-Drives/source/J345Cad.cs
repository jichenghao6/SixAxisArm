using System;
using System.Collections.Generic;
using System.IO;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public class J345Item : ShoulderItem
{
    public string Group { get; set; }
    public bool IncludeInDrive { get; set; }
}

public class J345Subassembly
{
    public string File { get; set; }
    public J345Item[] Instances { get; set; }
}

public class J345WorldCheck
{
    public string Name { get; set; }
    public string Part { get; set; }
    public double[] Transform { get; set; }
}

public class J345Layout
{
    public ShoulderPart[] Parts { get; set; }
    public Dictionary<string, string> Files { get; set; }
    public J345Subassembly[] Subassemblies { get; set; }
    public DriveArmItem[] WholeArm { get; set; }
    public J345WorldCheck[] WorldChecks { get; set; }
    public string[][] ThreadPairs { get; set; }
    public string[] ExportGeometryParts { get; set; }
    public Dictionary<string, double> ExportPartDensities { get; set; }
}

public partial class ArmCadBuilder
{
    private const string J345ArmFile = "SixAxisArm_J2_J5_Drives.SLDASM";

    public static void J345Layout(string root, string templates, string mode, string refresh)
    {
        var reader = new JavaScriptSerializer { MaxJsonLength = int.MaxValue };
        var layout = reader.Deserialize<J345Layout>(
            File.ReadAllText(Path.Combine(root, "source", "j345_layout.json")));
        ResolveFilesMap(root, layout.Files);
        ResolveDriveItems(root, layout.WholeArm);
        if (mode != "Verify")
            WithApplication(builder => builder.BuildJ345Layout(root, templates, layout, mode, refresh.Split(',')));
        WithApplication(builder => builder.VerifyJ345Layout(root, layout));
    }

    private void BuildJ345Layout(string root, string templates, J345Layout layout, string mode, string[] refresh)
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
            Console.WriteLine("Prepared J345 part " + spec.Name);
        }
        if (mode != "Build") return;

        foreach (var sub in layout.Subassemblies)
            BuildJ345Subassembly(root, templates, layout, sub);
        BuildJ345WholeArm(root, templates, layout.WholeArm);
    }

    private void BuildJ345Subassembly(string root, string templates, J345Layout layout, J345Subassembly sub)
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

    private void BuildJ345WholeArm(string root, string templates, DriveArmItem[] items)
    {
        string path = Path.Combine(root, "CAD", J345ArmFile);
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
            throw new InvalidOperationException("Full arm did not resolve all J2-J5 placements.");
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
        Console.WriteLine("Saved " + J345ArmFile + " with " + items.Length + " placements.");
    }

    private void VerifyJ345Layout(string root, J345Layout layout)
    {
        string output = Path.Combine(root, "output");
        var partDocs = new Dictionary<string, IModelDoc2>();
        massProperties.Clear();

        var worldSolids = new Dictionary<string, IBody2>();
        var worldChecksByPart = new Dictionary<string, List<J345WorldCheck>>();
        foreach (var chk in layout.WorldChecks)
        {
            if (!worldChecksByPart.ContainsKey(chk.Part))
                worldChecksByPart[chk.Part] = new List<J345WorldCheck>();
            worldChecksByPart[chk.Part].Add(chk);
        }

        foreach (var partName in layout.ExportGeometryParts)
        {
            string pPath = layout.Files[partName];
            IModelDoc2 doc = (IModelDoc2)app.GetOpenDocumentByName(pPath) ?? OpenNewOwned(pPath, swDocumentTypes_e.swDocPART);
            partDocs[partName] = doc;
            ExportDriveMesh(root, partName, (IPartDoc)doc);
            RecordMass(doc, new LinkSpec { Name = partName, Density = layout.ExportPartDensities[partName] });
            if (worldChecksByPart.ContainsKey(partName))
                foreach (var chk in worldChecksByPart[partName])
                    worldSolids[chk.Name] = SupportSolid(doc, chk.Transform);
        }
        File.WriteAllText(Path.Combine(output, "j345_cad_mass.json"),
            new JavaScriptSerializer().Serialize(massProperties));

        // Render subassembly previews (J3 elbow drive & J4/J5 wrist drives)
        foreach (var sub in layout.Subassemblies)
        {
            var subDoc = OpenNewOwned(Path.Combine(root, "CAD", sub.File), swDocumentTypes_e.swDocASSEMBLY);
            var asm = (IAssemblyDoc)subDoc;
            var children = (object[])asm.GetComponents(true);
            if (children == null || children.Length != sub.Instances.Length)
                throw new InvalidOperationException("Unexpected count in " + sub.File);
            ResolveSupportParts(root, sub.Instances, children, name => layout.Files[name]);
            subDoc.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
            SetDesktopView(subDoc);
            subDoc.GraphicsRedraw2();
            if (sub.File.StartsWith("J3_"))
                ShoulderPreview(subDoc, Path.Combine(output, "j3-elbow-drive.png"));
            else if (sub.File.StartsWith("J4_"))
                ShoulderPreview(subDoc, Path.Combine(output, "j4-forearm-drive.png"));
            else if (sub.File.StartsWith("J5_"))
                ShoulderPreview(subDoc, Path.Combine(output, "j5-wrist-drive.png"));
            CloseDriveDoc(subDoc);
        }

        // Open full six-axis arm and run native solid overlap checks against neighboring arm parts + within J345
        var armDoc = OpenNewOwned(Path.Combine(root, "CAD", J345ArmFile), swDocumentTypes_e.swDocASSEMBLY);
        var placements = new List<object>((object[])((IAssemblyDoc)armDoc).GetComponents(true));
        if (placements.Count != layout.WholeArm.Length)
            throw new InvalidOperationException("Unexpected full-arm placement count after reopen.");
        foreach (var item in layout.WholeArm)
        {
            int index = placements.FindIndex(part => DrivePoseMatches((IComponent2)part, item));
            if (index < 0) throw new InvalidOperationException("Unresolved full-arm part " + item.Name);
            placements.RemoveAt(index);
        }
        armDoc.ShowNamedView2("*Isometric", (int)swStandardViews_e.swIsometricView);
        SetDesktopView(armDoc);
        armDoc.GraphicsRedraw2();
        ShoulderPreview(armDoc, Path.Combine(output, "six-axis-j2-j5-drives.png"));

        // Collect neighboring single-part solids via direct open documents (after closing armDoc cleanly so refs don't clash)
        CloseDriveDoc(armDoc);

        var neighborSolids = new Dictionary<string, IBody2>();
        string[] neighborNames = {
            "WristPitch", "ToolCarrier", "ElbowCover", "ElbowPlug",
            "ElbowScrew1", "ElbowScrew2", "ElbowScrew3", "ElbowScrew4", "ElbowScrew5", "ElbowScrew6",
            "WristCover", "WristPlug", "WristScrew1", "WristScrew2", "WristScrew3", "WristScrew4",
            "J2 arm bolt 1", "J2 arm bolt 2", "J2 arm bolt 3", "J2 arm bolt 4"
        };
        var openNeighborDocs = new Dictionary<string, IModelDoc2>(StringComparer.OrdinalIgnoreCase);
        foreach (string nName in neighborNames)
        {
            var armItem = Array.Find(layout.WholeArm, w => w.Name == nName);
            if (armItem == null) throw new InvalidOperationException("Missing neighbor " + nName);
            IModelDoc2 nDoc;
            if (!openNeighborDocs.TryGetValue(armItem.File, out nDoc))
            {
                nDoc = (IModelDoc2)app.GetOpenDocumentByName(armItem.File) ?? OpenNewOwned(armItem.File, swDocumentTypes_e.swDocPART);
                openNeighborDocs[armItem.File] = nDoc;
            }
            neighborSolids[nName] = SupportSolid(nDoc, armItem.Transform);
        }

        // Also include J2 OutputSpindle and GT3_DrivenPulley64T at world pose (UpperArm origin [0, 0.025, 0.125], R_arm = [1,0,0, 0,0,-1, 0,1,0])
        string stagesRoot = Directory.GetParent(root).FullName;
        string j2OutPath = Path.Combine(stagesRoot, "SixAxisArm-J2-InputSupport", "CAD", "ID_OutputSpindle.SLDPRT");
        string j2PulleyPath = Path.Combine(stagesRoot, "SixAxisArm-J2-GT3", "CAD", "GT3_GT3_DrivenPulley64T.SLDPRT");
        var j2OutDoc = (IModelDoc2)app.GetOpenDocumentByName(j2OutPath) ?? OpenNewOwned(j2OutPath, swDocumentTypes_e.swDocPART);
        var j2PulleyDoc = (IModelDoc2)app.GetOpenDocumentByName(j2PulleyPath) ?? OpenNewOwned(j2PulleyPath, swDocumentTypes_e.swDocPART);
        double[] j2WorldPose = AsTransform(new[] { 1.0, 0, 0, 0, 0, -1, 0, 1, 0 }, new[] { 0.0, .025, .125 });
        neighborSolids["J2_OutputSpindle"] = SupportSolid(j2OutDoc, j2WorldPose);
        neighborSolids["GT3_DrivenPulley64T"] = SupportSolid(j2PulleyDoc, j2WorldPose);

        int pairCount = 0;
        int internalHits = 0;
        var internalList = new List<string>(worldSolids.Keys);
        for (int i = 0; i < internalList.Count; i++)
        {
            for (int j = i + 1; j < internalList.Count; j++)
            {
                string a = internalList[i], b = internalList[j];
                if (J345ThreadPair(layout, a, b)) continue;
                pairCount++;
                if (SupportOverlap(worldSolids[a], worldSolids[b], a, b)) internalHits++;
            }
        }
        int neighborHits = 0;
        foreach (var kvA in worldSolids)
        {
            foreach (var kvB in neighborSolids)
            {
                if (J345ThreadPair(layout, kvA.Key, kvB.Key)) continue;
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
            Overlaps = new { J345Internal = internalHits, HostAndNeighbor = neighborHits },
            FitScope = "Native SolidWorks 2024 solids in world home pose across all J3/J4/J5 drive components, UpperArm_J3Interface, Forearm_J4Housing, WristRoll_J5Housing, WristPitch, ToolCarrier, ElbowCover/Plug/Screws, WristCover/Plug/Screws, J2_M4WebBolt_1..4, OutputSpindle and GT3_DrivenPulley64T; skips declared M3/M4 thread engagements in ThreadPairs."
        };
        File.WriteAllText(Path.Combine(output, "j345_native_verification.json"),
            new JavaScriptSerializer().Serialize(report));
        if (internalHits > 0 || neighborHits > 0)
            throw new InvalidOperationException("J345 native solid overlap detected: internal=" + internalHits + ", neighbor=" + neighborHits);
        Console.WriteLine("Verified J345 native CAD: " + pairCount + " solid pairs checked, 0 overlaps.");
    }

    private static bool J345ThreadPair(J345Layout layout, string a, string b)
    {
        if (layout.ThreadPairs == null) return false;
        foreach (var pair in layout.ThreadPairs)
            if ((a == pair[0] && b == pair[1]) || (a == pair[1] && b == pair[0])) return true;
        return false;
    }
}
