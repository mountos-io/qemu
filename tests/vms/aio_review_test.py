#!/usr/bin/env python3
# Gate for the test hooks of the vms-aio model (needs a hooks build):
#   nested-submit  a submit from a bottom half during the overlap wait of
#                  another submit: strict=on ends QEMU with status 122, and
#                  strict=off passes the nested request ("nested=1") and keeps
#                  the first one.
#   cancel-fault   strict=off: a faulted request that is cancelled before the
#                  host finished it leaves the fault count (the cancel line
#                  reports faults=0).
# Run inside the vms-t1 image with the fork tree at /vmsqemu, and the e2e
# folder of the orrery tree (helpers) at E2E (default /t). Exit status 0 only
# when every case passes.
import os
import sys
import tempfile
import time

sys.path.insert(0, os.environ.get('E2E', '/t'))
import aioscope_test as A  # noqa: E402
from aioscope_test import SLOW, HELD, Vm, wait_for, lines, kv, drives, disk  # noqa: E402

DRIVE = 'format=raw,aio=threads,werror=report,rerror=report,detect-zeroes=off'


def case_nested_submit(d):
  bad, info = [], {}
  for strict in (True, False):
    tr = os.path.join(d, 'nest%d.aio' % strict)
    img = disk(d, 'nest%d.raw' % strict)
    vm = Vm(d, ['-object', 'vms-aio-model,id=a,%s,strict=%s,trace=%s' % (SLOW, 'on' if strict else 'off', tr), '-S',
                '-drive', 'file=%s,if=none,id=vh,%s' % (img, DRIVE),
                '-device', 'virtio-blk-pci,%s,drive=vh' % HELD], 'n%d' % strict,
            {'VMS_AIO_READY_DELAY_MS': '800', 'VMS_AIO_NEST_SUBMIT': '1'})
    try:
      vm.hmp('qemu-io vh "aio_write -P 0xaa 0 4k"')
      # The second write waits for the unfinished first one; a bottom half
      # submits a third inside that wait.
      try:
        vm.hmp('qemu-io vh "aio_write -P 0xbb 0 4k"')
      except (OSError, ValueError):
        pass
      if strict:
        # The HMP command is current, so the error text goes to the monitor.
        try:
          rc = vm.p.wait(A.TMO)
        except Exception:
          rc = None
        info['strict'] = 'exit %s' % rc
        if rc != A.STRICT_EXIT:
          bad.append('strict: rc=%s, want %d' % (rc, A.STRICT_EXIT))
      else:
        wait_for(lambda: any(l.startswith('pass ') and 'nested=1' in l for l in lines(tr)), 'nested pass line', 5)
        subs = [kv(l)['seq'] for l in lines(tr) if l.startswith('submit ')]
        info['plain'] = 'submits %s' % subs
        if subs != ['0', '1']:
          bad.append('plain: submit seqs %s, want 0 and 1' % subs)
    except RuntimeError as e:
      bad.append('%s: %s %r' % ('strict' if strict else 'plain', e, vm.err().strip()[-200:]))
    finally:
      vm.kill()
  return bad, info


def case_cancel_fault(d):
  tr = os.path.join(d, 'cf.aio')
  model = 'vms-aio-model,id=a,%s,strict=off,eio-read-ppm=1000000,trace=%s' % (SLOW, tr)
  vm = Vm(d, ['-object', model] + drives(d, [('ide', 'ide-hd,bus=ide.0')]) + ['-S'], 'cf',
          {'VMS_AIO_HOLD_ANY': '1', 'VMS_AIO_READY_DELAY_MS': '60000', 'VMS_AIO_READY_DELAY_ALL': '1'})
  bad, info = [], {}
  try:
    vm.cmd('cont')
    try:
      wait_for(lambda: A.held(tr) or any(l.startswith('pass ') for l in lines(tr)), 'the IDE boot read')
    except RuntimeError:
      return ['no IDE boot read'], info
    if not A.held(tr):
      return [], {'skip': 'build without test hooks'}
    vm.cmd('stop')
    try:
      vm.cmd('system_reset')
    except (OSError, ValueError):
      pass
    wait_for(lambda: any(l.startswith('cancel ') for l in lines(tr)), 'cancel line', 5)
    time.sleep(0.3)
    c = [kv(l) for l in lines(tr) if l.startswith('cancel ')]
    info['cancel'] = c
    if not c or any(x.get('host') != '1' for x in c):
      bad.append('cancel lines %s' % c)
    elif c[-1].get('faults') != '0':
      bad.append('faults after the cancel of unfinished faulted reads: %s' % c[-1].get('faults'))
  except RuntimeError as e:
    bad.append('%s %r' % (e, vm.err().strip()[-200:]))
  finally:
    vm.kill()
  return bad, info


CASES = [('nested-submit', case_nested_submit), ('cancel-fault', case_cancel_fault)]
if __name__ == '__main__':
  only = sys.argv[1:]
  fails = 0
  for name, fn in CASES:
    if only and name not in only:
      continue
    d = tempfile.mkdtemp(prefix='ar-')
    try:
      bad, info = fn(d)
    except Exception as e:
      bad, info = ['%s: %s' % (type(e).__name__, e)], {}
    print('%-14s %s %s' % (name, 'ok' if not bad else 'FAIL %s' % bad, info))
    fails += bool(bad)
  print('aioreview fails=%d' % fails)
  sys.exit(1 if fails else 0)
