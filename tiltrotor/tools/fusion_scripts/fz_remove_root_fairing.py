# Fusion MCP script: remove the v19 lofted root fairing (the two joins, eight ruled lofts, their sketches and planes)
# from the airframe_fixed component. Later features (v20 pusher, v21 saddles etc.) are root base bodies and unaffected.
import adsk.core, adsk.fusion
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    comp = None
    for i in range(root.occurrences.count):
        if root.occurrences.item(i).component.name == 'airframe_fixed': comp = root.occurrences.item(i).component
    feats = comp.features
    def pw():
        for b in comp.bRepBodies:
            if b.name == 'pod_wing_v5': return b
    v0 = pw().volume
    # the fairing joins are the last two combine features of the component (tool bodies named root_fairing_*)
    combs = [feats.combineFeatures.item(i) for i in range(feats.combineFeatures.count)]
    n_c = 0
    for cf in reversed(combs[-2:]):                 # newest first: deleting the older join first breaks the newer one's recompute
        n_c += 1 if cf.deleteMe() else 0
    lofts = [feats.loftFeatures.item(i) for i in range(feats.loftFeatures.count)]
    n_l = 0
    for lf in reversed(lofts):
        try:
            if lf.bodies.count and lf.bodies.item(0).name.startswith('root_fairing'): n_l += 1 if lf.deleteMe() else 0
        except Exception: pass
    n_s = 0
    for sk in list(comp.sketches):
        if sk.name.startswith('root_fairing'): n_s += 1 if sk.deleteMe() else 0
    n_p = 0
    for pl in list(comp.constructionPlanes):
        if pl.name.startswith('root_fairing'):
            try: n_p += 1 if pl.deleteMe() else 0
            except Exception: pass
    b = pw()
    print('removed: combines %d, lofts %d, sketches %d, planes %d | pod_wing_v5 vol %.1f -> %.1f cm3, faces %d (v18 had 6766.7 / 59)' % (n_c, n_l, n_s, n_p, v0, b.volume, b.faces.count))
    left = [x.name for x in comp.bRepBodies if x.name.startswith('root_fairing')]
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('leftover fairing bodies:', left, '| bodies total', n_all, '| timeline', des.timeline.count)
