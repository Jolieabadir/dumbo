# full rebuild order after any geometry change
for s_ in ['v8_servos', 'v8_legs', 'v8_power', 'v8_frame', 'v8_casters', 'v8_hardware', 's3_looks', 's3_fillet']:
    exec(open('/Users/jolie/Downloads/dumbo_build/' + s_ + '.py').read())
    open('/Users/jolie/Downloads/dumbo_build/pipeline_log.txt', 'a').write(s_ + ': ' + open('/Users/jolie/Downloads/dumbo_build/log.txt').read()[:300] + '\n')
