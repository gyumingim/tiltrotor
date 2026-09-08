import adsk.core, adsk.fusion, json
MASS_JSON = 'C:/Users/a3162/Documents/GitHub/tiltrotor/tiltrotor/outputs/fusion/mass_cg_v50.json'
MOVES = {'battery_6S2P_21700': (0, -10.0, 0), 'camera_gimbal_60x60': (0, -15.0, 0), 'esc_pdb': (0, -165.0, 0), 'fc_gps_board': (0, 80.0, -15.0)}
NP_MM = 464.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.0f,%.0f] y[%.0f,%.0f] z[%.1f,%.1f]' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get(); feats = root.features
    d = json.load(open(MASS_JSON, encoding='utf-8')); cy, cz = d['cg_y'], d['cg_z']
    for b in root.bRepBodies:
        if b.name.startswith(('CG_est', 'NP_vlm')) and b.isVisible: b.name = 'old_' + b.name; b.isVisible = False
    def marker(name, x, y, z, r):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: bb = root.bRepBodies.add(tmp.createSphere(Pt(x, y, z), r/10.0), bf); bb.name = name
        finally: bf.finishEdit()
        return bf.bodies.item(bf.bodies.count - 1)
    marker('CG_est_v50_Y%.0f_z%.0f' % (cy, cz), 0.0, cy, cz, 6.0); marker('NP_vlm_Y%.0f' % NP_MM, 0.0, NP_MM, cz, 4.0)
    print('CG marker (0, %.1f, %.1f); SM %.1f %%' % (cy, cz, 100*(NP_MM - cy)/200))
    em = des.exportManager; opts = em.createSTEPExportOptions('C:/Users/a3162/Documents/GitHub/tiltrotor/tiltrotor/fusion/recon_shape_v50.step', root); print('STEP ->', em.execute(opts))
    print('save ->', app.activeDocument.save('v50: 몸통 벽 5 mm(안쪽 3.8 mm 두껍게) + 뚜껑 3개(위 Y −20~295 ±60°, 카메라 창 125~225, FC 바닥 해치 365~455, 틈 0.5) + 내부 배치(배터리 −2~138, 카메라 130~220, ESC 225~285, FC 60×60 380~440); 추정 CG Y %.1f (SM %.1f %%), 질량 5.55 kg' % (cy, 100*(NP_MM - cy)/200)))
