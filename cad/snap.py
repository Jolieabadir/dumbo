# Saves screenshots of the v9 body (mantle hidden) for the design review -> dumbo_build/astra/view_*.png
import adsk.core, adsk.fusion, os
app = adsk.core.Application.get(); d = adsk.fusion.Design.cast(app.activeProduct); root = d.rootComponent
OUT = '/Users/jolie/Downloads/dumbo_build/astra/'; os.makedirs(OUT, exist_ok=True)
hidden = []
for o in root.occurrences:
    if o.component.name.startswith(("Mantle", "Ear fin", "Battery hatch", "Hardware mantle")) and o.isLightBulbOn:
        o.isLightBulbOn = False; hidden.append(o)
vp = app.activeViewport; cam = vp.camera
views = {"iso": adsk.core.ViewOrientations.IsoTopRightViewOrientation, "top": adsk.core.ViewOrientations.TopViewOrientation,
         "bottom": adsk.core.ViewOrientations.BottomViewOrientation, "front": adsk.core.ViewOrientations.FrontViewOrientation,
         "right": adsk.core.ViewOrientations.RightViewOrientation}
for name, orient in views.items():
    c = vp.camera; c.viewOrientation = orient; c.isFitView = True; vp.camera = c; vp.fit(); adsk.doEvents()
    vp.saveAsImageFile(OUT + f"view_{name}.png", 1600, 1000)
# close-ups: deck top and one corner from below
c = vp.camera; c.viewOrientation = adsk.core.ViewOrientations.TopViewOrientation; vp.camera = c; vp.fit()
c = vp.camera; c.isFitView = False
c.target = adsk.core.Point3D.create(0, 13.2, 0); c.eye = adsk.core.Point3D.create(0, 60, 0); c.upVector = adsk.core.Vector3D.create(1, 0, 0)
c.viewExtents = 180.0; vp.camera = c; adsk.doEvents(); vp.saveAsImageFile(OUT + "view_deck_closeup.png", 1600, 1000)
c = vp.camera; c.target = adsk.core.Point3D.create(8.8, 10, -9.0); c.eye = adsk.core.Point3D.create(12, -20, -14); c.upVector = adsk.core.Vector3D.create(0, 0, -1)
c.viewExtents = 160.0; vp.camera = c; adsk.doEvents(); vp.saveAsImageFile(OUT + "view_cornerFL_below.png", 1600, 1000)
for o in hidden: o.isLightBulbOn = True
c = vp.camera; c.viewOrientation = adsk.core.ViewOrientations.IsoTopRightViewOrientation; c.isFitView = True; vp.camera = c; vp.fit()
print("saved", sorted(os.listdir(OUT)))
