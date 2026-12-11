"""Tk angle/tick panel. All device operations run outside the GUI thread."""
from __future__ import annotations
import json
from pathlib import Path
import queue
import tkinter as tk
from tkinter import ttk,messagebox

from .controller import AngleController
from .model import AXES,AXIS_INDEX,HOME_TICKS,TICKS_PER_DEGREE,angle_to_tick,tick_to_angle

NAMES={'base':'底座 J1','shoulder':'肩部 J2','elbow':'肘部 J3','wrist':'腕部 J4','gripper':'夹爪'}
ROOT=Path(__file__).resolve().parents[1]

def error_text(error):
    if isinstance(error,dict):
        return ': '.join(str(error[key]) for key in ('code','message') if error.get(key))
    return str(error) if error is not None else ''

class AngleWindow:
    def __init__(self, config_path=ROOT/'config/arm.json', *, controller=None):
        self.controller=controller or AngleController(config_path)
        self.root=tk.Tk();self.root.title('机械臂角度控制 · dev9')
        self.root.geometry('1150x790');self.root.minsize(1000,730)
        self.root.option_add('*Font',('Microsoft YaHei UI',11))
        self.root.configure(bg='#edf2f6')
        style=ttk.Style(self.root);style.theme_use('clam')
        style.configure('TFrame',background='#edf2f6');style.configure('TLabel',background='#edf2f6',foreground='#213f57')
        style.configure('TCheckbutton',background='#edf2f6');style.configure('TButton',padding=(10,7))
        style.configure('Go.TButton',background='#116d83',foreground='white')
        body=ttk.Frame(self.root,padding=22);body.pack(fill='both',expand=True)
        head=ttk.Frame(body);head.pack(fill='x')
        ttk.Label(head,text='关节角度控制',font=('Microsoft YaHei UI',22,'bold')).pack(side='left')
        ttk.Label(head,text='原HOME参考角度 · 六舵机 / 五通道').pack(side='right')
        self.notice=tk.StringVar(value='未连接。默认Mock模式，不占用真实串口。')
        self.notice_label=ttk.Label(body,textvariable=self.notice,wraplength=1070)
        self.notice_label.pack(fill='x',pady=(8,14))
        bar=ttk.Frame(body);bar.pack(fill='x')
        self.mode=tk.StringVar(value='Mock 仿真');self.port=tk.StringVar(value='COM3')
        self.mode_box=ttk.Combobox(bar,textvariable=self.mode,values=('Mock 仿真','真实机械臂'),state='readonly',width=13)
        self.mode_box.pack(side='left')
        ttk.Label(bar,text='串口').pack(side='left',padx=(12,4))
        self.port_entry=ttk.Entry(bar,textvariable=self.port,width=9);self.port_entry.pack(side='left')
        self.connect_button=ttk.Button(bar,text='连接',style='Go.TButton',command=self.connect);self.connect_button.pack(side='left',padx=9)
        self.disconnect_button=ttk.Button(bar,text='断开并释放端口',command=lambda:self.invoke(self.controller.disconnect));self.disconnect_button.pack(side='left')
        self.stop_button=tk.Button(bar,text='停止  [空格 / Esc]',command=lambda:self.invoke(self.controller.stop),
            bg='#bf3532',fg='white',relief='flat',padx=20,pady=8,font=('Microsoft YaHei UI',12,'bold'))
        self.stop_button.pack(side='right')
        self.site_ready=tk.BooleanVar(value=False)
        ttk.Checkbutton(body,text='真实控制前确认：运动范围已清空，我可立即断开动力电源',variable=self.site_ready).pack(anchor='w',pady=(10,12))
        settings=ttk.Frame(body);settings.pack(fill='x',pady=(0,12))
        self.unit=tk.StringVar(value='tick');self.previous_unit='tick'
        ttk.Label(settings,text='目标输入单位').pack(side='left')
        self.units=ttk.Combobox(settings,textvariable=self.unit,state='readonly',values=('tick','角度 °'),width=9)
        self.units.pack(side='left',padx=(6,18));self.units.bind('<<ComboboxSelected>>',self.change_unit)
        self.speed=tk.StringVar(value=f"{self.controller.config['motion']['speed_deg_s']:.6f}")
        self.acceleration=tk.StringVar(value=str(self.controller.config['motion']['acceleration_raw']))
        ttk.Label(settings,text='速度 °/秒').pack(side='left');ttk.Entry(settings,textvariable=self.speed,width=10).pack(side='left',padx=(5,14))
        ttk.Label(settings,text='加速度原始值 1–20').pack(side='left');ttk.Entry(settings,textvariable=self.acceleration,width=6).pack(side='left',padx=5)
        ttk.Label(settings,text='复位使用单独保存的低速参数',font=('Microsoft YaHei UI',10)).pack(side='right')
        table=ttk.Frame(body);table.pack(fill='x')
        for col,label in enumerate(('关节','实际角度 °','实际 tick','目标输入','当前目标 °','软限位 °','')):
            ttk.Label(table,text=label,font=('Microsoft YaHei UI',10,'bold')).grid(row=0,column=col,sticky='w',padx=6,pady=(0,8))
        table.columnconfigure(3,weight=1);table.columnconfigure(5,weight=1)
        self.values={};self.inputs={};self.target_labels={};self.axis_buttons=[]
        for row,axis in enumerate(AXES,1):
            ttk.Label(table,text=NAMES[axis],font=('Microsoft YaHei UI',12,'bold')).grid(row=row,column=0,sticky='w',padx=6,pady=13)
            actual=tk.StringVar(value='—');tick=tk.StringVar(value='—');target=tk.StringVar(value=str(HOME_TICKS[AXIS_INDEX[axis]]));display=tk.StringVar(value='—')
            self.values[axis]=(actual,tick);self.inputs[axis]=target;self.target_labels[axis]=display
            ttk.Label(table,textvariable=actual,font=('Consolas',13)).grid(row=row,column=1,sticky='w',padx=6)
            ttk.Label(table,textvariable=tick,font=('Consolas',12)).grid(row=row,column=2,sticky='w',padx=6)
            entry=ttk.Entry(table,textvariable=target,width=12,justify='right');entry.grid(row=row,column=3,sticky='ew',padx=6)
            entry.bind('<Return>',lambda e,a=axis:self.move_axis(a))
            ttk.Label(table,textvariable=display).grid(row=row,column=4,padx=6,sticky='w')
            bounds=self.controller.config['axes'][axis]
            ttk.Label(table,text=f"{bounds['min_deg']:.2f} ～ {bounds['max_deg']:.2f}",font=('Microsoft YaHei UI',10)).grid(row=row,column=5,padx=6,sticky='w')
            button=ttk.Button(table,text='移动此关节',command=lambda a=axis:self.move_axis(a));button.grid(row=row,column=6,padx=6)
            self.axis_buttons.append(button)
        self.follower=tk.StringVar(value='肩部两舵机联动；夹爪为舵机角度，不是毫米开度。')
        ttk.Label(body,textvariable=self.follower,font=('Microsoft YaHei UI',10)).pack(anchor='w',pady=(10,14))
        actions=ttk.Frame(body);actions.pack(fill='x')
        self.pose_button=ttk.Button(actions,text='多关节同步移动',style='Go.TButton',command=self.move_pose);self.pose_button.pack(side='left')
        self.fill_button=ttk.Button(actions,text='填入当前位置',command=self.fill);self.fill_button.pack(side='left',padx=8)
        self.save_button=ttk.Button(actions,text='保存输入为安全姿态',command=self.save_safe);self.save_button.pack(side='left')
        self.reset_button=ttk.Button(actions,text='确认并低速复位',command=self.reset);self.reset_button.pack(side='right')
        self.safe_text=tk.StringVar();ttk.Label(body,textvariable=self.safe_text,wraplength=1060,font=('Microsoft YaHei UI',10)).pack(anchor='w',pady=(12,5))
        lower=ttk.Frame(body);lower.pack(fill='x',pady=(2,10))
        self.default_button=ttk.Button(lower,text='安全姿态设为原HOME',command=self.use_home);self.default_button.pack(side='left')
        self.error_kind=tk.StringVar(value='timeout')
        ttk.Label(lower,text='Mock异常').pack(side='left',padx=(20,5))
        self.error_box=ttk.Combobox(lower,textvariable=self.error_kind,state='readonly',values=('timeout','disconnect','servo_error','arrival_timeout','stale'),width=16)
        self.error_box.pack(side='left')
        self.inject_button=ttk.Button(lower,text='注入下一次动作',command=lambda:self.invoke(lambda:self.controller.inject_error(self.error_kind.get())))
        self.inject_button.pack(side='left',padx=6)
        self.state_text=tk.StringVar(value='未连接；没有后台串口读取。')
        ttk.Label(body,textvariable=self.state_text,font=('Microsoft YaHei UI',10)).pack(anchor='w',pady=(4,7))
        self.log=tk.Text(body,height=6,wrap='word',relief='flat',bg='white',fg='#213f57',state='disabled')
        self.log.pack(fill='both',expand=True)
        self.root.bind('<Escape>',lambda e:self.invoke(self.controller.stop))
        self.root.bind('<space>',lambda e:self.invoke(self.controller.stop))
        self.root.protocol('WM_DELETE_WINDOW',lambda:self.invoke(lambda:self.controller.disconnect(close_window=True)))
        self.poll()

    def invoke(self,callback):
        try:return callback()
        except Exception as exc:
            self.notice.set(str(exc));self.notice_label.configure(foreground='#b92e2a')
            self.controller.emit('warning',str(exc))

    def connect(self):
        return self.invoke(lambda:self.controller.connect('hardware' if self.mode.get()=='真实机械臂' else 'mock',
                    self.port.get(),confirmed=self.site_ready.get()))

    def angles(self):
        result={}
        for axis in AXES:
            raw=self.inputs[axis].get().strip()
            if self.unit.get()=='tick':
                try:value=int(raw)
                except ValueError:raise ValueError(NAMES[axis]+'的tick必须是整数。') from None
                result[axis]=tick_to_angle(self.controller.config,axis,value)
            else:result[axis]=float(raw)
        return result

    def change_unit(self,event=None):
        new=self.unit.get();old=self.previous_unit
        if new==old:return
        values={}
        try:
            for axis in AXES:
                raw=self.inputs[axis].get().strip()
                values[axis]=tick_to_angle(self.controller.config,axis,int(raw)) if old=='tick' else float(raw)
            for axis,value in values.items():
                self.inputs[axis].set(str(angle_to_tick(self.controller.config,axis,value)) if new=='tick' else str(value))
            self.previous_unit=new
        except Exception as exc:
            self.unit.set(old);self.notice.set('单位未切换：'+str(exc))

    def parameters(self):return dict(speed_deg_s=float(self.speed.get()),acceleration_raw=int(self.acceleration.get()))
    def move_axis(self,axis):
        def action():
            raw=self.inputs[axis].get().strip()
            angle=tick_to_angle(self.controller.config,axis,int(raw)) if self.unit.get()=='tick' else float(raw)
            return self.controller.move_axis(axis,angle,**self.parameters())
        return self.invoke(action)
    def move_pose(self):return self.invoke(lambda:self.controller.move_pose(self.angles(),**self.parameters()))
    def fill(self):
        state=self.controller.snapshot()
        if not state or not state.get('feedback_valid'):return
        for axis,value in state['angles_deg'].items():
            self.inputs[axis].set(str(state['positions'][AXIS_INDEX[axis]]) if self.unit.get()=='tick' else str(value))

    def safe_description(self):
        safe=self.controller.config['safe_pose']
        values=' / '.join(str(v) for v in safe['targets_ticks'])
        return f"{'原保存HOME' if safe['type']=='board_home' else '自定义安全姿态'}：{values} tick；{safe['speed_ticks_s']/TICKS_PER_DEGREE:.2f}°/秒，加速度 {safe['acceleration_raw']}"

    def save_safe(self):
        def action():
            angles=self.angles()
            if messagebox.askyesno('保存安全姿态','将当前五个输入目标保存为软件安全姿态？\n\n自定义复位速度为1.76°/秒、加速度原始值1。\n本次只保存配置，不移动、不改变主板原HOME。',parent=self.root):
                self.controller.save_safe_pose(angles,confirmed=True)
        return self.invoke(action)
    def use_home(self):
        if messagebox.askyesno('保存原HOME','将软件安全姿态设为原保存HOME？\n只保存配置，不执行回位。',parent=self.root):
            self.invoke(lambda:self.controller.use_board_home(confirmed=True))
    def reset(self):
        if messagebox.askyesno('确认低速复位',self.safe_description()+'\n\n确认路径已净空并开始回位？\n运动中可随时点击停止，或按空格/Esc。',parent=self.root):
            self.invoke(lambda:self.controller.reset(confirmed=True))

    def poll(self):
        while True:
            try:row=self.controller.messages.get_nowait()
            except queue.Empty:break
            detail=error_text(row.get('error'))
            message=row['message']+(' '+detail if detail else '')
            self.notice.set(message);self.notice_label.configure(foreground='#b92e2a' if row['kind']=='error' else '#213f57')
            self.log.configure(state='normal');self.log.insert('end',row.get('at','')[11:19]+'  '+message+'\n')
            self.log.see('end');self.log.configure(state='disabled')
            if row['kind']=='connected':self.fill()
            if row['kind']=='closed':
                self.controller.shutdown();self.root.destroy();return
        state=self.controller.check_health()
        failure=self.controller.failure
        if failure is not None:
            prefix='已断开；上次故障：' if self.controller.phase=='idle' and self.controller.driver is None else '操作失败；已禁止新目标。 '
            self.notice.set(prefix+error_text(failure));self.notice_label.configure(foreground='#b92e2a')
        if state and 'angles_deg' in state:
            for axis in AXES:
                self.values[axis][0].set(f"{state['angles_deg'][axis]:+.3f}")
                self.values[axis][1].set(str(state['positions'][AXIS_INDEX[axis]]))
                value=state['target_angles_deg'][axis]
                self.target_labels[axis].set('—' if value is None else f'{value:+.3f}')
            self.follower.set(f"从肩反馈：{state['positions'][2]} tick / {state['follower_angle_deg']:+.3f}°。普通肩联动总和4096；原HOME保留独立双肩位置。")
            moving=not state.get('stationary',True)
            valid='实时反馈' if state.get('connected') and state.get('feedback_valid') else '最后反馈 / 无效'
            self.state_text.set(f"{valid}    {'运动中' if moving else '已静止'}    "+
                ('扭矩开启' if all(state.get('torques',[])) else '扭矩未全开')+
                f"    {'Mock插值，非实机动力学' if self.controller.mode=='mock' else '真实dev9'}")
        phase=self.controller.phase;ready=phase=='ready' and failure is None and not self.controller.stop_pending
        for button in self.axis_buttons+[self.pose_button,self.reset_button,self.fill_button]:button.configure(state='normal' if ready else 'disabled')
        self.connect_button.configure(state='normal' if phase in ('idle','fault') and self.controller.driver is None else 'disabled')
        self.disconnect_button.configure(state='normal' if self.controller.driver is not None and not self.controller.closing else 'disabled')
        self.mode_box.configure(state='readonly' if phase in ('idle','fault') and self.controller.driver is None else 'disabled')
        for button in (self.save_button,self.default_button):button.configure(state='normal' if phase in ('idle','ready') else 'disabled')
        self.inject_button.configure(state='normal' if ready and self.controller.mode=='mock' else 'disabled')
        self.safe_text.set(self.safe_description())
        self.root.after(100,self.poll)

    def run(self):self.root.mainloop()
