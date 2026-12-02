"""Run with Rhino 8 RunPythonScript after building the Grasshopper project in Release."""
import os

import clr
import Rhino
import System
from Rhino.Geometry import Interval, Mesh, Plane
from System.Reflection import Assembly


def verify():
    Rhino.RhinoApp.GetPlugInObject("Grasshopper").LoadEditor()
    clr.AddReference("Grasshopper")
    clr.AddReference("Eto")
    from Eto.Forms import UITimer
    from Grasshopper import Instances
    from Grasshopper.Kernel import GH_Document, GH_RuntimeMessageLevel, GH_SolutionMode
    from Grasshopper.Kernel.Parameters import Param_Mesh
    from Grasshopper.Kernel.Types import GH_Integer, GH_Mesh

    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    plugin = Assembly.LoadFile(os.path.join(
        root, "src", "InstantMeshes.Grasshopper", "bin", "Release", "net8.0",
        "InstantMeshes.Grasshopper.gha"))
    grid = Mesh.CreateFromPlane(Plane.WorldXY, Interval(0, 100), Interval(0, 100), 200, 200)

    enabled = GH_Document.EnableSolutions
    GH_Document.EnableSolutions = True
    try:
        for name, density_index in [("RemeshComponent", 1), ("TypedRemeshComponent", 3)]:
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
                canvas = Instances.ActiveCanvas
                modifiers_enabled = canvas.ModifiersEnabled
                ui_ticks = []

                def on_tick(sender, args):
                    if solver.Message.startswith("Remeshing") and doc.SolutionDepth > 0:
                        ui_ticks.append(canvas.ModifiersEnabled)
                        if cancel:
                            doc.RequestAbortSolution()

                timer = UITimer()
                timer.Interval = 0.02
                timer.Elapsed += on_tick
                for target, cancel in [(500, True), (500, False), (1200, False), (1200, False)]:
                    del ui_ticks[:]
                    density.PersistentData.Clear()
                    density.SetPersistentData(GH_Integer(target))
                    timer.Start()
                    try:
                        doc.NewSolution(True, GH_SolutionMode.Silent)
                    finally:
                        timer.Stop()
                    assert canvas.ModifiersEnabled == modifiers_enabled
                    if cancel:
                        assert ui_ticks and not any(ui_ticks), name + " did not process guarded UI events"
                        assert downstream.VolatileDataCount == 0
                        assert "Remeshing cancelled." in list(solver.RuntimeMessages(GH_RuntimeMessageLevel.Warning))
                        continue
                    # Read immediately after this solution. The old component needed a second solution.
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
                    if len(counts) < 3:
                        assert len(ui_ticks) >= 2, name + " blocked the UI timer during remeshing"
                        assert not any(ui_ticks), name + " allowed canvas edits during remeshing"
                timer.Elapsed -= on_tick
                assert counts[0] != counts[1] and counts[1] == counts[2]
            finally:
                doc.Dispose()
    finally:
        GH_Document.EnableSolutions = enabled
        grid.Dispose()
    print("Both components delivered finished meshes and matching counts in each solution.")


def single_value(parameter):
    items = list(parameter.VolatileData.AllData(True))
    assert len(items) == 1 and items[0] is not None, "Missing output on " + parameter.Name
    return items[0].Value


if __name__ == "__main__":
    verify()
