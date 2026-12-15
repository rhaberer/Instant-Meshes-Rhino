"""Run with Rhino 8 RunPythonScript after building the Grasshopper project in Release."""
import os
import time
import traceback

import clr
import Rhino
import System
import scriptcontext
from Rhino.Geometry import Interval, Mesh, Plane
from System.Reflection import Assembly


def cases(report):
    Rhino.RhinoApp.GetPlugInObject("Grasshopper").LoadEditor()
    clr.AddReference("Grasshopper")
    report("Grasshopper editor loaded")
    yield
    from Grasshopper import Instances
    from Grasshopper.Kernel import GH_Document, GH_RuntimeMessageLevel, GH_SolutionMode, IGH_ActiveObject
    from Grasshopper.Kernel.Data import GH_Path
    from Grasshopper.Kernel.Parameters import Param_Mesh, Param_String
    from Grasshopper.Kernel.Types import GH_Integer, GH_Mesh, GH_String

    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    plugin = Assembly.LoadFile(os.path.join(
        root, "src", "InstantMeshes.Grasshopper", "bin", "Release", "net8.0",
        "InstantMeshes.Grasshopper.gha"))
    grid = Mesh.CreateFromPlane(Plane.WorldXY, Interval(0, 100), Interval(0, 100), 200, 200)

    canvas = Instances.ActiveCanvas
    # The profiler widget and document total both read the interface property.
    processor_time = clr.GetClrType(IGH_ActiveObject).GetProperty("ProcessorTime")
    previous_document = canvas.Document
    enabled = GH_Document.EnableSolutions
    GH_Document.EnableSolutions = True
    try:
        for name, density_index in [("RemeshComponent", 1), ("TypedRemeshComponent", 3)]:
            report("Testing " + name)
            doc = GH_Document()
            try:
                solver = System.Activator.CreateInstance(
                    plugin.GetType("InstantMeshes.GrasshopperHost." + name, True))
                source = Param_Mesh()
                source.SetPersistentData(GH_Mesh(grid.DuplicateMesh()))
                solver.Params.Input[0].AddSource(source)
                downstream = Param_Mesh()
                downstream.AddSource(solver.Params.Output[0])
                downstream_status = Param_String()
                downstream_status.AddSource(solver.Params.Output[3])
                for obj in [source, solver, downstream, downstream_status]:
                    doc.AddObject(obj, False)
                doc.Enabled = True

                density = solver.Params.Input[density_index]
                def set_workers(count):
                    parameter = solver.Params.Input[13 if name == "TypedRemeshComponent" else 2]
                    parameter.PersistentData.Clear()
                    value = GH_Integer(count) if name == "TypedRemeshComponent" else GH_String("-t " + str(count))
                    parameter.SetPersistentData(value)

                set_workers(1)
                counts = []
                checksums = {}
                for target in [500, 1200, 1200]:
                    density.PersistentData.Clear()
                    density.SetPersistentData(GH_Integer(target))
                    deadline = time.time() + 10
                    while not GH_Document.EnableSolutions:
                        assert time.time() < deadline, "Grasshopper has disabled solutions"
                        GH_Document.EnableSolutions = True
                        yield
                    doc.NewSolution(True, GH_SolutionMode.Silent)
                    # A detached document still provides same-solution output to scripted callers.
                    if downstream.VolatileDataCount != 1:
                        raise AssertionError("{0} returned {1} meshes (phase {2}, solver enabled {3}). {4} {5}".format(
                            name, downstream.VolatileDataCount, solver.Phase, GH_Document.EnableSolutions,
                            list(solver.RuntimeMessages(GH_RuntimeMessageLevel.Error)),
                            [str(item) for item in solver.Params.Output[3].VolatileData.AllData(True)]))
                    mesh = single_value(downstream)
                    assert mesh.IsValid
                    assert mesh.Vertices.Count == single_value(solver.Params.Output[1])
                    assert mesh.Faces.Count == single_value(solver.Params.Output[2])
                    assert single_value(solver.Params.Output[3]).startswith("Complete")
                    counts.append(mesh.Faces.Count)
                    checksums[target] = mesh.DataCRC(0)
                assert counts[0] != counts[1] and counts[1] == counts[2]
                # On the canvas, change the target again while the first worker is pending.
                report(name + " passed detached document checks")
                Instances.DocumentServer.AddDocument(doc)
                canvas.Document = doc
                previous_status = single_value(downstream_status)
                set_workers(4)
                starts = []

                def record_start(sender, args):
                    starts.append(processor_time.GetValue(solver, None).TotalMilliseconds)

                doc.SolutionStart += record_start
                for target in [700, 900, 500]:
                    density.PersistentData.Clear()
                    density.SetPersistentData(GH_Integer(target))
                    solver.ExpireSolution(False)
                    doc.NewSolution(False, GH_SolutionMode.Silent)
                    assert doc.SolutionDepth == 0 and solver.Message.startswith("Remeshing"), name
                    assert single_value(downstream).DataCRC(0) == checksums[1200]
                    assert single_value(downstream_status) == previous_status
                    assert single_value(solver.Params.Output[3]).startswith("Remeshing")
                    pending_ms = solver.ProcessorTime.TotalMilliseconds
                    assert pending_ms > 0
                    yield  # Return to the real host event loop with the canvas editable.

                report(name + " kept the previous result through successive target changes")
                deadline = time.time() + 30
                while not any(downstream.VolatileData.AllData(True)) or single_value(downstream_status) == previous_status:
                    assert time.time() < deadline, name + " did not publish its background result"
                    yield
                mesh = single_value(downstream)
                assert mesh.IsValid and mesh.Faces.Count == counts[0]
                assert mesh.DataCRC(0) == checksums[500]
                assert single_value(solver.Params.Output[1]) == mesh.Vertices.Count
                assert single_value(solver.Params.Output[2]) == mesh.Faces.Count
                status = single_value(solver.Params.Output[3])
                assert status.startswith("Complete")
                assert single_value(downstream_status) == status
                solve_ms = float(status.split("solve ")[1].split(" ")[0])
                doc.SolutionStart -= record_start
                elapsed_ms = processor_time.GetValue(solver, None).TotalMilliseconds
                assert starts[-1] >= max(pending_ms, solve_ms - 0.05), ("Publication lost timing", starts, status)
                assert doc.ObjectSpan.TotalMilliseconds >= elapsed_ms
                assert elapsed_ms >= max(pending_ms, solve_ms - 0.05), (elapsed_ms, status)
                yield
                assert solver.ProcessorTime.TotalMilliseconds == elapsed_ms, "Profiler kept running"
                report("{0} profiler {1:.1f} ms, solver {2:.1f} ms".format(name, elapsed_ms, solve_ms))
                cache_timer = System.Diagnostics.Stopwatch.StartNew()
                solver.ExpireSolution(False)
                doc.NewSolution(False, GH_SolutionMode.Silent)
                assert solver.ProcessorTime <= cache_timer.Elapsed, "Cache hit retained old solve time"
                assert solver.Message.startswith("Cached") and "last solve" in solver.Message, solver.Message
                while not downstream_status.VolatileDataCount or "solve 0.0 ms" not in single_value(downstream_status):
                    assert time.time() < deadline, name + " did not publish its cached result"
                    yield
                assert single_value(downstream).Faces.Count == counts[0]
                assert "solve 0.0 ms" in single_value(solver.Params.Output[3])

                # Exercise the Escape handler while the previous mesh is still visible.
                density.PersistentData.Clear()
                density.SetPersistentData(GH_Integer(850))
                solver.ExpireSolution(False)
                doc.NewSolution(False, GH_SolutionMode.Silent)
                assert solver.Message.startswith("Remeshing")
                assert single_value(downstream).DataCRC(0) == checksums[500]
                yield
                assert solver.Message.startswith("Remeshing")
                flags = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic
                handler = plugin.GetType("InstantMeshes.GrasshopperHost.RemeshComponentBase").GetMethod("OnEscape", flags)
                handler.Invoke(solver, System.Array[System.Object]([None, System.EventArgs.Empty]))
                deadline = time.time() + 30
                while not downstream_status.VolatileDataCount or "cancelled" not in single_value(downstream_status):
                    assert time.time() < deadline, name + " did not publish cancellation"
                    yield
                assert not any(downstream.VolatileData.AllData(True))
                assert list(solver.RuntimeMessages(GH_RuntimeMessageLevel.Warning))
                report(name + " deferred downstream updates and published cancellation")

                # Preserve branch matching across a batch containing a solver error.
                density.PersistentData.Clear()
                for branch, target in enumerate([1200, -1, 500]):
                    density.PersistentData.Append(GH_Integer(target), GH_Path(branch))
                doc.NewSolution(True, GH_SolutionMode.Silent)
                deadline = time.time() + 30
                while solver.Message.startswith("Remeshing") or not list(solver.RuntimeMessages(GH_RuntimeMessageLevel.Error)):
                    assert time.time() < deadline, name + " did not report the failed iteration"
                    yield
                meshes = [item.Value for item in downstream.VolatileData.AllData(True)]
                assert [mesh.Faces.Count for mesh in meshes] == [counts[1], counts[0]]
                assert [mesh.DataCRC(0) for mesh in meshes] == [checksums[1200], checksums[500]]
                report(name + " preserved both serial mesh checksums in a four-worker batch")
                statuses = [item.Value for item in solver.Params.Output[3].VolatileData.AllData(True)]
                assert len(statuses) == 3 and "positive" in statuses[1]
                assert statuses[0].startswith("Complete") and statuses[2].startswith("Complete")

                # Disconnect the required geometry during a solve, then reconnect and recover.
                density.PersistentData.Clear()
                density.SetPersistentData(GH_Integer(750))
                solver.ExpireSolution(False)
                doc.NewSolution(False, GH_SolutionMode.Silent)
                assert solver.Message.startswith("Remeshing")
                assert [item.Value.DataCRC(0) for item in downstream.VolatileData.AllData(True)] == [
                    checksums[1200], checksums[500]]
                solver.Params.Input[0].RemoveSource(source)
                doc.NewSolution(False, GH_SolutionMode.Silent)
                assert not solver.Message and not any(downstream.VolatileData.AllData(True))
                yield
                assert not any(downstream.VolatileData.AllData(True))
                solver.Params.Input[0].AddSource(source)
                doc.NewSolution(True, GH_SolutionMode.Silent)
                deadline = time.time() + 30
                while not any(downstream.VolatileData.AllData(True)):
                    assert time.time() < deadline, name + " did not recover after reconnection"
                    yield
                assert single_value(downstream).Faces.Count == single_value(solver.Params.Output[2])

                density.PersistentData.Clear()
                density.SetPersistentData(GH_Integer(500))
                doc.NewSolution(True, GH_SolutionMode.Silent)
                assert solver.Message.startswith("Remeshing")
                canvas.Document = previous_document
                yield
                canvas.Document = doc
                deadline = time.time() + 30
                while not any(downstream.VolatileData.AllData(True)):
                    assert time.time() < deadline, name + " did not recover after switching documents"
                    yield
                assert single_value(downstream).Faces.Count == counts[0]

                # Mutate the live source without expiring it. Only the publication check
                # can detect these changes to an object whose identity and counts are stable.
                for edit, target in [("vertex", 810), ("face", 820)]:
                    density.PersistentData.Clear()
                    density.SetPersistentData(GH_Integer(target))
                    solver.ExpireSolution(False)
                    doc.NewSolution(False, GH_SolutionMode.Silent)
                    assert solver.Message.startswith("Remeshing")
                    live = single_value(source)
                    if edit == "vertex":
                        point = live.Vertices.Point3dAt(1500)
                        live.Vertices.SetVertex(1500, point.X + 0.125, point.Y, point.Z)
                    else:
                        face = live.Faces[450]
                        live.Faces.SetFace(450, face.B, face.C, face.D, face.A)
                    # The next solution must reject the obsolete result and start a replacement.
                    messages = []
                    def record_solution(sender, args):
                        messages.append(solver.Message)

                    doc.SolutionEnd += record_solution
                    try:
                        deadline = time.time() + 30
                        while solver.Message.startswith("Remeshing") or not any(downstream.VolatileData.AllData(True)):
                            assert time.time() < deadline, name + " did not recover from " + edit + " edit"
                            yield
                    finally:
                        doc.SolutionEnd -= record_solution
                    assert any(message.startswith("Remeshing") for message in messages), edit
                    assert single_value(downstream).IsValid
                    solver.ExpireSolution(False)
                    doc.NewSolution(False, GH_SolutionMode.Silent)
                    assert "solve 0.0 ms" in single_value(solver.Params.Output[3]), edit
                report(name + " detected in-place vertex and face edits during remeshing")
            finally:
                if canvas.Document == doc:
                    canvas.Document = previous_document
                if Instances.DocumentServer.Contains(doc):
                    Instances.DocumentServer.RemoveDocument(doc)
                doc.Dispose()

        for step in guide_cases(plugin, root, canvas, previous_document, report):
            yield step
    finally:
        GH_Document.EnableSolutions = enabled
        grid.Dispose()


def guide_cases(plugin, root, canvas, previous_document, report):
    clr.AddReference("GH_IO")
    from GH_IO.Serialization import GH_Archive
    from Grasshopper import Instances
    from Grasshopper.Kernel import GH_Document, GH_Exposure, GH_RuntimeMessageLevel, GH_SolutionMode
    from Grasshopper.Kernel.Parameters import Param_Curve, Param_Mesh
    from Grasshopper.Kernel.Types import GH_Curve, GH_Integer, GH_Mesh, GH_Number
    from Rhino.Geometry import Arc, ArcCurve, LineCurve, Point3d

    solver_type = plugin.GetType("InstantMeshes.GrasshopperHost.TypedRemeshComponent", True)
    legacy_type = plugin.GetType("InstantMeshes.GrasshopperHost.LegacyTypedRemeshComponent", True)
    legacy = System.Activator.CreateInstance(legacy_type)
    solver = System.Activator.CreateInstance(solver_type)
    assert legacy.Obsolete and legacy.Exposure == GH_Exposure.hidden
    assert not solver.Obsolete and solver.ComponentGuid != legacy.ComponentGuid
    archive = GH_Archive()
    assert archive.ReadFromFile(os.path.join(root, "examples", "Instant Meshes - Typed.gh"))
    objects = archive.GetRootNode.FindChunk("Definition").FindChunk("DefinitionObjects")
    saved = next(chunk for chunk in objects.Chunks
                 if chunk.Name == "Object" and chunk.GetGuid("GUID") == legacy.ComponentGuid)
    assert legacy.Read(saved.FindChunk("Container"))
    assert archive.MessageCount(False, True, True) == 0
    assert legacy.Params.Input.Count == 15 and legacy.Params.Output.Count == 4
    assert [param.Name for param in list(solver.Params.Input)[-3:]] == [
        "Orientation Guides", "Edge Path Guides", "Guide Strength"]
    report("Typed example loaded with the original input layout and OLD status")

    doc = GH_Document()
    grid = Mesh.CreateFromPlane(Plane.WorldXY, Interval(0, 100), Interval(0, 100), 60, 60)
    try:
        legacy = System.Activator.CreateInstance(legacy_type)
        source = Param_Mesh()
        source.SetPersistentData(GH_Mesh(grid))
        legacy.Params.Input[0].AddSource(source)
        legacy.Params.Input[1].SetPersistentData(GH_Number(5.0))
        legacy.Params.Input[13].PersistentData.Clear()
        legacy.Params.Input[13].SetPersistentData(GH_Integer(1))
        downstream = Param_Mesh()
        downstream.AddSource(legacy.Params.Output[0])
        for obj in [source, legacy, downstream]:
            doc.AddObject(obj, False)
        doc.Enabled = True
        doc.NewSolution(True, GH_SolutionMode.Silent)
        legacy_crc = single_value(downstream).DataCRC(0)
        upgrader = System.Activator.CreateInstance(plugin.GetType("InstantMeshes.GrasshopperHost.TypedRemeshUpgrade", True))
        solver = upgrader.Upgrade(legacy, doc)
        assert solver is not None and solver.ComponentGuid == upgrader.UpgradeTo
        assert solver.Params.Input.Count == 18
        assert solver.Params.Input[0].Sources[0] == source
        assert downstream.Sources[0] == solver.Params.Output[0]
        doc.NewSolution(True, GH_SolutionMode.Silent)
        assert single_value(solver.Params.Input[13]) == 1
        assert single_value(downstream).DataCRC(0) == legacy_crc
        report("Manual upgrade kept input and output wires, saved settings, and unguided geometry")
        orientation, edge_path, strength = list(solver.Params.Input)[-3:]

        start, end = Point3d(15, 35, 2), Point3d(85, 60, 2)
        guide = GH_Curve(LineCurve(start, end))
        doc.NewSolution(True, GH_SolutionMode.Silent)
        free_alignment, _ = guide_quality(single_value(downstream), start, end)
        orientation.SetPersistentData(guide)
        doc.NewSolution(True, GH_SolutionMode.Silent)
        alignment, orientation_distance = guide_quality(single_value(downstream), start, end)
        assert alignment > 0.998 and alignment > free_alignment + 0.003

        orientation.PersistentData.Clear()
        edge_path.SetPersistentData(guide)
        strength.PersistentData.Clear()
        strength.SetPersistentData(GH_Number(1.0))
        doc.NewSolution(True, GH_SolutionMode.Silent)
        assert downstream.VolatileDataCount == 1, str(list(solver.RuntimeMessages(GH_RuntimeMessageLevel.Error)))
        _, edge_distance = guide_quality(single_value(downstream), start, end)
        assert edge_distance < orientation_distance * 0.4

        updated = GH_Archive()
        assert updated.AppendObject(solver, "Component")
        restored = System.Activator.CreateInstance(solver_type)
        assert updated.ExtractObject(restored, "Component")
        assert list(restored.Params.Input)[-2].PersistentDataCount == 1
        assert list(restored.Params.Input)[-1].PersistentDataCount == 1
        assert updated.MessageCount(False, True, True) == 0

        # A development build saved the 18-port layout under the legacy ID.
        draft = updated.GetRootNode.FindChunk("Component")
        draft.SetBoolean("GuideInputs", True)
        restored_legacy = System.Activator.CreateInstance(legacy_type)
        assert restored_legacy.Read(draft)
        assert restored_legacy.Params.Input.Count == 18
        assert list(restored_legacy.Params.Input)[-2].PersistentDataCount == 1
        assert updated.MessageCount(False, True, True) == 0

        Instances.DocumentServer.AddDocument(doc)
        canvas.Document = doc
        start.Y += 13
        end.Y += 13
        edge_path.PersistentData.Clear()
        guide_source = Param_Curve()
        doc.AddObject(guide_source, False)
        guide_source.SetPersistentData(GH_Curve(LineCurve(start, end)))
        edge_path.AddSource(guide_source)
        arc = Arc(Point3d(15, 9, 2), Point3d(50, 22, 2), Point3d(85, 33, 2))
        orientation.SetPersistentData(GH_Curve(ArcCurve(arc)))
        doc.NewSolution(True, GH_SolutionMode.Silent)
        assert solver.Message.startswith("Remeshing"), str(list(solver.RuntimeMessages(GH_RuntimeMessageLevel.Error)))
        assert not any(downstream.VolatileData.AllData(True)), "Published a mesh from the previous guide"
        # Move only the incoming guide while the mesh snapshot is still reusable.
        assert single_value(guide_source).Translate(0.0, 9.0, 0.0)
        start.Y += 9
        end.Y += 9
        deadline = time.time() + 30
        while not any(downstream.VolatileData.AllData(True)):
            assert time.time() < deadline, "The edited guide did not publish its background result"
            yield
        _, moved_distance = guide_quality(single_value(downstream), start, end)
        assert moved_distance < 0.5
        strength.PersistentData.Clear()
        strength.SetPersistentData(GH_Number(0.5))
        doc.NewSolution(True, GH_SolutionMode.Silent)
        assert solver.Message.startswith("Remeshing")
        edge_path.RemoveSource(guide_source)
        orientation.PersistentData.Clear()
        doc.NewSolution(True, GH_SolutionMode.Silent)
        deadline = time.time() + 30
        while not any(downstream.VolatileData.AllData(True)):
            assert time.time() < deadline, "Removing guides did not publish the unguided mesh"
            yield
        assert single_value(downstream).DataCRC(0) == legacy_crc
        report("Both guide modes, guide archive data, and background guide edits passed")
    finally:
        if canvas.Document == doc:
            canvas.Document = previous_document
        if Instances.DocumentServer.Contains(doc):
            Instances.DocumentServer.RemoveDocument(doc)
        doc.Dispose()
        grid.Dispose()


def guide_quality(mesh, start, end):
    from Rhino.Geometry import Point3d, Vector3d

    assert mesh.IsValid
    tangent = end - start
    tangent.Unitize()
    segments = [mesh.TopologyEdges.EdgeLine(i) for i in range(mesh.TopologyEdges.Count)]
    edges = [(segment, abs(Vector3d.Multiply(segment.UnitTangent, tangent))) for segment in segments]
    alignment, distance = 0.0, 0.0
    for i in range(16):
        t = 0.125 + 0.05 * i
        point = Point3d(start.X + t * (end.X - start.X), start.Y + t * (end.Y - start.Y), 0)
        nearby = [(segment.DistanceTo(point, True), dot) for segment, dot in edges]
        alignment += max(dot for gap, dot in nearby if gap < 3.0)
        distance += min(gap for gap, dot in nearby if dot >= 0.96)
    return alignment / 16, distance / 16


def single_value(parameter):
    items = list(parameter.VolatileData.AllData(True))
    assert len(items) == 1 and items[0] is not None, "Missing output on " + parameter.Name
    return items[0].Value


def verify(on_done=None, report=Rhino.RhinoApp.WriteLine):
    clr.AddReference("Eto")
    from Eto.Forms import UITimer
    steps = cases(report)
    timer = UITimer()
    timer.Interval = 0.02

    running = [False]

    def advance(sender, args):
        if running[0]:
            return
        running[0] = True
        try:
            next(steps)
        except StopIteration:
            message = "PASS: component outputs, curve guidance, and guide archive compatibility."
        except Exception:
            message = traceback.format_exc()
        else:
            return
        finally:
            running[0] = False
        timer.Stop()
        timer.Elapsed -= advance
        scriptcontext.sticky.pop(timer_key, None)
        report(message)
        if on_done:
            on_done(message)

    timer_key = "instant-meshes-output-test-" + str(System.Guid.NewGuid())
    scriptcontext.sticky[timer_key] = timer
    timer.Elapsed += advance
    timer.Start()


if __name__ == "__main__":
    verify()
