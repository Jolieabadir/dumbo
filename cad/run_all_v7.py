_B = '/Users/jolie/Downloads/dumbo_build/'
_LOG = _B + 'log.txt'; _PL = _B + 'pipeline_log.txt'
open(_PL, 'w').write('')
for _s in ('purge.py', 'looks.py', 'shots_shell.py', 'shots.py', 'shots_v2.py', 'shots_v3.py', 'explode.py', 'context.py', 'dims.py', 'gait_v2.py', 'export_step.py'):
    try:
        exec(open(_B + _s).read(), {'__name__': '__dumbo__'})
        open(_PL, 'a').write(f"== {_s}: {open(_LOG).read()[:300]}\n")
    except Exception as _e:
        open(_PL, 'a').write(f"== {_s} FAILED: {_e}\n")
try:
    import adsk.core
    adsk.core.Application.get().activeDocument.save('Casters v7: shared mid-side sleeves; BusLinker stacked on Pi')
    open(_PL, 'a').write("== saved\n")
except Exception as _e:
    open(_PL, 'a').write(f"== save failed: {_e}\n")
open(_PL, 'a').write("ALL DONE\n")
