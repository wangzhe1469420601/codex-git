"""Hold-to-move panel backed exclusively by UnifiedControlService."""
from concurrent.futures import ThreadPoolExecutor
import queue
import tkinter as tk


def _press_if_held(service, axis, direction, token, current_token):
    if current_token()!=token:return {'status':'cancelled_before_dispatch'}
    return service.press(axis,direction,speed_ticks_s=40,acceleration_raw=2)


def run_manual(service):
    root=tk.Tk(); root.title('机械臂统一控制 · 按住运动，松开停止')
    root.geometry('520x380')
    status=tk.StringVar(value='已取得控制会话。按住方向键按钮运动，松开停止。')
    tk.Label(root,textvariable=status,wraplength=480,justify='left').pack(padx=16,pady=12)
    panel=tk.Frame(root); panel.pack(fill='both',expand=True,padx=16)
    executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='manual-control')
    messages=queue.Queue(); pressed=None; generation=0; closing=False; failed=False; close_errors=[]

    def submit(fn):
        def work():
            try: messages.put(('ok',fn()))
            except BaseException as exc: messages.put(('error',str(exc)))
        executor.submit(work)

    def release(event=None):
        nonlocal pressed,generation
        if pressed is not None:
            pressed=None
            submit(service.release)

    def press(axis,direction):
        nonlocal pressed,generation
        if closing or failed or pressed is not None: return
        generation+=1
        token=generation
        pressed=(axis,direction,token)
        status.set('正在运动；松开立即请求停止。')
        submit(lambda:_press_if_held(service,axis,direction,token,
               lambda:pressed[2] if pressed is not None and not closing and not failed else None))

    names=[('base','底座'),('shoulder','肩部'),('elbow','肘部'),('wrist','腕部'),('gripper','夹爪')]
    for row,(axis,label) in enumerate(names):
        tk.Label(panel,text=label,width=10).grid(row=row,column=0,pady=6)
        for col,direction in enumerate((-1,1),start=1):
            text=('张开' if direction<0 else '闭合') if axis=='gripper' else ('负方向' if direction<0 else '正方向')
            button=tk.Button(panel,text=text,width=16,takefocus=False)
            button.grid(row=row,column=col,padx=8,pady=6)
            button.bind('<ButtonPress-1>',lambda event,a=axis,d=direction:press(a,d))
            button.bind('<ButtonRelease-1>',release)
            button.bind('<Leave>',release)
    root.bind_all('<ButtonRelease-1>',release,add='+')
    root.bind('<FocusOut>',release)
    root.bind('<Escape>',release)

    def close_window():
        nonlocal closing
        if closing: return
        closing=True; release()
        def finish():
            try: service.end(); messages.put(('closed',None))
            except BaseException as exc: messages.put(('close_error',str(exc)))
        executor.submit(finish)
        status.set('正在确认停止并释放控制会话…')

    def poll():
        nonlocal failed
        while True:
            try:kind,value=messages.get_nowait()
            except queue.Empty:break
            if kind in ('closed','close_error'):
                if kind=='close_error':
                    close_errors.append(value)
                    root.destroy(); return
                root.destroy(); return
            if kind=='error':
                failed=True; release(); status.set('控制失败，已禁止继续运动：'+value)
            elif pressed is None and not closing and isinstance(value,dict) and value.get('status')=='stopped':
                status.set('已停止。按住方向按钮继续，关闭窗口结束会话。')
        if getattr(service,'failure',None) is not None and not failed:
            failed=True; release(); status.set('控制会话异常，已禁止继续运动；请关闭窗口查看记录。')
        root.after(50,poll)
    root.protocol('WM_DELETE_WINDOW',close_window)
    root.after(50,poll)
    try:root.mainloop()
    finally:executor.shutdown(wait=True,cancel_futures=False)
    if close_errors:raise RuntimeError('Manual cleanup failed: '+close_errors[0])
    if failed:raise RuntimeError('Manual control failed; inspect the run events')
