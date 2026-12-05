# Runs purge -> looks -> shots_shell -> shots in one go. Paste into Fusion Text Commands (Py):
#   exec(open('/Users/jolie/Downloads/dumbo_build/run_shots.py').read())
import os
B = '/Users/jolie/Downloads/dumbo_build/'
for s in ('purge.py', 'looks.py', 'shots_shell.py', 'shots.py'):
    exec(open(B + s).read())
    print('ran', s, '->', open(B + 'log.txt').read()[:120])
