import adsk.core
_ok = adsk.core.Application.get().activeDocument.save('Step 3 detailed CAD: HTD-35H STEP servos, Astra four-bar, pods, frame, power deck, casters v8, mantle details, animations')
open('/Users/jolie/Downloads/dumbo_build/pipeline_log.txt','a').write('manual save: %s\n' % _ok)
