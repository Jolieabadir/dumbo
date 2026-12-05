B='/Users/jolie/Downloads/dumbo_build/'
def _pl(t): open(B+'pipeline_log.txt','a').write(t+'\n')
try:
    exec(open(B+'s3_mass.py').read()); _pl('mass2: ' + open(B+'log.txt').read()[:200])
except Exception as e: _pl('mass2 ERR %s' % e)
try:
    exec(open(B+'s3_bom.py').read()); _pl('bom2 ok')
except Exception as e: _pl('bom2 ERR %s' % e)
try:
    SHOTS=['pose_trot','pose_quad','pose_sit','pose_reach','detail_pod','detail_caster']; exec(open(B+'s3_shots.py').read()); _pl('reshoot ok')
except Exception as e: _pl('reshoot ERR %s' % e)
adsk.core.Application.get().activeDocument.save('Step 3: Delrin caster balls, final shots'); _pl('saved2')
