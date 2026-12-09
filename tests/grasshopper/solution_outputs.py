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
    from Grasshopper.Kernel import GH_Document, GH_RuntimeMessageLevel, GH_SolutionMode
    from Grasshopper.Kernel.Data import GH_Path
    from Grasshopper.Kernel.Parameters import Param_Mesh
    from Grasshopper.Kernel.Types import GH_Integer, GH_Mesh

    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    plugin = Assembly.LoadFile(os.path.join(
        root, "src", "InstantMeshes.Grasshopper", "bin", "Release", "net8.0",
        "InstantMeshes.Grasshopper.gha"))
    grid = Mesh.CreateFromPlane(Plane.WorldXY, Interval(0, 100), Interval(0, 100), 200, 200)

    canvas = Instances.ActiveCanvas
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
                source.SetPersistentData(GH_Mesh(grid))
                solver.Params.Input[0].AddSource(source)
                downstream = Param_Mesh()
                downstream.AddSource(solver.Params.Output[0])
                for obj in [source, solver, downstream]:
                    doc.AddObject(obj, False)
                doc.Enabled = True

                density = solver.Params.Input[density_index]
                counts = []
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
                assert counts[0] != counts[1] and counts[1] == counts[2]
                # On the canvas, change the target again while the first worker is pending.
                report(name + " passed detached document checks")
                Instances.DocumentServer.AddDocument(doc)
                canvas.Document = doc
                for target in [700, 500]:
                    density.PersistentData.Clear()
                    density.SetPersistentData(GH_Integer(target))
                    doc.NewSolution(True, GH_SolutionMode.Silent)
                    assert doc.SolutionDepth == 0 and solver.Message.startswith("Remeshing"), name
                    assert not any(downstream.VolatileData.AllData(True)), name + " published a stale mesh"
                    assert single_value(solver.Params.Output[3]).startswith("Remeshing")
                    yield  # Return to the real host event loop with the canvas editable.

                report(name + " returned to the canvas for both targets")
                deadline = time.time() + 30
                while not any(downstream.VolatileData.AllData(True)):
                    assert time.time() < deadline, name + " did not publish its background result"
                    yield
                mesh = single_value(downstream)
                assert mesh.IsValid and mesh.Faces.Count == counts[0]
                assert single_value(solver.Params.Output[1]) == mesh.Vertices.Count
                assert single_value(solver.Params.Output[2]) == mesh.Faces.Count
                assert single_value(solver.Params.Output[3]).startswith("Complete")
                doc.NewSolution(True, GH_SolutionMode.Silent)
                assert single_value(downstream).Faces.Count == counts[0]
                assert "solve 0.0 ms" in single_value(solver.Params.Output[3])

                # Preserve branch matching across a batch containing a solver error.
                density.PersistentData.Clear()
                for branch, target in enumerate([1200, -1, 500]):
                    density.PersistentData.Append(GH_Integer(target), GH_Path(branch))
                doc.NewSolution(True, GH_SolutionMode.Silent)
                deadline = time.time() + 30
                while solver.Message.startswith("Remeshing") or not list(solver.RuntimeMessages(GH_RuntimeMessageLevel.Error)):
                    assert time.time() < deadline, name + " did not report the failed iteration"
                    yield
                assert [item.Value.Faces.Count for item in downstream.VolatileData.AllData(True)] == [counts[1], counts[0]]
                statuses = [item.Value for item in solver.Params.Output[3].VolatileData.AllData(True)]
                assert len(statuses) == 3 and "positive" in statuses[1]
                assert statuses[0].startswith("Complete") and statuses[2].startswith("Complete")

                # Disconnect the required geometry during a solve, then reconnect and recover.
                density.PersistentData.Clear()
                density.SetPersistentData(GH_Integer(750))
                doc.NewSolution(True, GH_SolutionMode.Silent)
                assert solver.Message.startswith("Remeshing")
                solver.Params.Input[0].RemoveSource(source)
                doc.NewSolution(True, GH_SolutionMode.Silent)
                assert not solver.Message and not any(downstream.VolatileData.AllData(True))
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
            finally:
                if canvas.Document == doc:
                    canvas.Document = previous_document
                if Instances.DocumentServer.Contains(doc):
                    Instances.DocumentServer.RemoveDocument(doc)
                doc.Dispose()
    finally:
        GH_Document.EnableSolutions = enabled
        grid.Dispose()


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
            message = "PASS: both components published matching downstream meshes in detached and interactive documents."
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
