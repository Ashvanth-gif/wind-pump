"""Fusion 360 script: wind-driven leakhole piston pump (crank angle 0).
Values are in mm (Y is up in this code, mapped to Z up in Fusion). Edit the values below and run again in a new design."""
import math
import adsk.core, adsk.fusion

STROKE, BORE, HOLE = 80.0, 50.0, 5.0      # HOLE = 0 gives the normal pump
ROD = 2 * STROKE                          # crank radius x 4
SHAFT_Y, ROTOR_Z, TOWER_Z = 320.0, 300.0, 240.0
ROTOR_R, BLADES = 130.0, 12

P = lambda x, y, z: adsk.core.Point3D.create(x / 10, -z / 10, y / 10)  # cm, Z up
V = lambda x, y, z: adsk.core.Vector3D.create(x, -z, y)


def run(context):
    app = adsk.core.Application.get()
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        tm = adsk.fusion.TemporaryBRepManager.get()

        def cyl(a, b, r):
            return tm.createCylinderOrCone(P(*a), r / 10, P(*b), r / 10)

        def box(c, size, xdir=(1, 0, 0), ydir=(0, 1, 0)):
            return tm.createBox(adsk.core.OrientedBoundingBox3D.create(
                P(*c), V(*xdir), V(*ydir), *[s / 10 for s in size]))

        def cut(body, tool):
            tm.booleanOperation(body, tool, adsk.fusion.BooleanTypes.DifferenceBooleanType)
            return body

        def part(name, *bodies):
            occ = design.rootComponent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            comp = occ.component
            comp.name = name
            if design.designType == adsk.fusion.DesignTypes.ParametricDesignType:
                base = comp.features.baseFeatures.add()
                base.startEdit()
                for body in bodies:
                    comp.bRepBodies.add(body, base)
                base.finishEdit()
            else:
                for body in bodies:
                    comp.bRepBodies.add(body)

        r = STROKE / 2
        pin_y = SHAFT_Y + r
        slide_y = pin_y - ROD
        piston_y = slide_y - 42
        rb = BORE / 2

        part("Platform", box((0, -6, 60), (380, 12, 660)))

        legs = []
        for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            legs.append(cyl((i * 85, 0, TOWER_Z + j * 75), (i * 15, 300, TOWER_Z + j * 15), 4.5))
        corner = lambda i, j, h: (i * (85 - 70 * h / 3), 100 * h, TOWER_Z + j * (75 - 60 * h / 3))
        ring = ((-1, -1), (1, -1), (1, 1), (-1, 1))
        for n, a in enumerate(ring):
            b = ring[(n + 1) % 4]
            for h in range(3):
                legs.append(cyl(corner(*a, h), corner(*b, h + 1), 2.2))
                legs.append(cyl(corner(*a, h + 1), corner(*b, h + 1), 3))
        part("Tower", *legs)
        part("Bearing block", cut(box((0, 308, TOWER_Z), (40, 40, 40)),
                                  cyl((0, SHAFT_Y, 200), (0, SHAFT_Y, 280), 6)))

        part("Rotor shaft", cyl((0, SHAFT_Y, -30), (0, SHAFT_Y, ROTOR_Z), 6))
        part("Hub", cyl((0, SHAFT_Y, ROTOR_Z - 10), (0, SHAFT_Y, ROTOR_Z + 10), 22))
        pitch = math.radians(25)
        for k in range(BLADES):
            a = 2 * math.pi * k / BLADES
            radial = (-math.sin(a), math.cos(a), 0)
            tangent = (math.cos(a) * math.cos(pitch), math.sin(a) * math.cos(pitch), math.sin(pitch))
            mid = (20 + ROTOR_R) / 2
            part("Blade %d" % (k + 1), box(
                (radial[0] * mid, SHAFT_Y + radial[1] * mid, ROTOR_Z),
                (26, ROTOR_R - 20, 1.5), tangent, radial))
        part("Wind vane", cyl((0, SHAFT_Y, TOWER_Z), (0, 415, 150), 2.5),
             box((0, 415, 135), (3, 45, 65)))

        part("Crank", box((0, SHAFT_Y + r / 2, -5), (14, r + 14, 6)),
             cyl((0, pin_y, -8), (0, pin_y, 20), 5))
        part("Connecting rod", cut(cut(box((0, (pin_y + slide_y) / 2, 13), (10, ROD + 14, 5)),
                                       cyl((0, pin_y, 0), (0, pin_y, 30), 5)),
                                   cyl((0, slide_y, 0), (0, slide_y, 30), 4)))
        part("Crosshead", cyl((0, slide_y, -7), (0, slide_y, 20), 4),
             cyl((0, slide_y - 10, 0), (0, slide_y, 0), 8))
        part("Piston rod", cyl((0, piston_y + 9, 0), (0, slide_y - 8, 0), 3.5))

        piston = cyl((0, piston_y - 9, 0), (0, piston_y + 9, 0), rb - 0.2)
        if HOLE > 0:
            x = rb / 2
            cut(piston, cyl((x, piston_y - 12, 0), (x, piston_y + 12, 0), HOLE / 2))
        part("Piston", piston)

        part("Cylinder (acrylic)", cut(cyl((0, 51, 0), (0, 187, 0), rb + 3),
                                       cyl((0, 40, 0), (0, 200, 0), rb)))
        base = cyl((0, 39, 0), (0, 51, 0), rb + 6)
        for x in (-12, 12):
            cut(base, cyl((x, 30, 0), (x, 60, 0), 5))
        part("Cylinder base", base)
        part("Cylinder head", cut(cyl((0, 187, 0), (0, 195, 0), rb + 6),
                                  cyl((0, 180, 0), (0, 200, 0), 5)))
        for name, x in (("Inlet", -60), ("Outlet", 60)):
            part(name + " check valve", cut(cyl((x - 14, 27, 0), (x + 14, 27, 0), 14),
                                            cyl((x - 16, 27, 0), (x + 16, 27, 0), 10)))
        app.activeViewport.fit()
    except Exception as e:
        app.userInterface.messageBox("Script failed: %s" % e)
