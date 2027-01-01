"""Two parallel follow-ups, kept separate from the main six-pair comparison."""
from concurrent.futures import ThreadPoolExecutor
from study.meeting04.run import execute, HERE
import csv
import sys
import time

if __name__=='__main__':
    batch=sys.argv[1]
    baseline=sys.argv[2:]==['--original']
    if not batch.isalnum() or sys.argv[2:] not in ([],['--original']):
        raise SystemExit('Use a new batch name')
    jobs=[dict(variant=v,id=f'{batch}-{k}',module='study.meeting04.'+m,
               seed=2026124101+k,wifi=41000+k,domain=d,original_bay=baseline and k==4)
          for v,k,m,d in [('offset',4,'limited',94),('narrow',6,'observe' if baseline else 'confirm',96)]]
    with (HERE/(batch+'.csv')).open('x',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(jobs[0]))
        writer.writeheader()
        writer.writerows(jobs)
    with ThreadPoolExecutor(max_workers=2) as pool:
        a=pool.submit(execute,jobs[0])
        time.sleep(4)
        b=pool.submit(execute,jobs[1])
        a.result()
        b.result()
