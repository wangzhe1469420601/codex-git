"""Tk angle/tick panel. All device operations run outside the GUI thread."""
from __future__ import annotations
import json
import math
from pathlib import Path
import queue
import tkinter as tk
from tkinter import ttk,messagebox,filedialog

from .controller import AngleController
from .model import AXES,AXIS_INDEX,HOME_TICKS,TICKS_PER_DEGREE,angle_to_tick,tick_to_angle

NAMES={'base':'底座 J1','shoulder':'肩部 J2','elbow':'肘部 J3','wrist':'腕部 J4','gripper':'夹爪'}
ROOT=Path(__file__).resolve().parents[1]
TOOL_DESCRIPTION='已确认CAD固定TCP：G中(108.536, 0, -10.208) mm，T开合不改变TCP。Mock使用CAD尺寸和模拟编码器映射。'

def error_text(error):
    if isinstance(error,dict):
        return ': '.join(str(error[key]) for key in ('code','message') if error.get(key))
    return str(error) if error is not None else ''

class AngleWindow:
    def __init__(self, config_path=ROOT/'config/arm.json', *, controller=None):
        self.controller=controller or AngleController(config_path)
        self.tool_held=None
        self.tool_pointer_down=False
        self.tool_futures=[]
        self.root=tk.Tk();self.root.title('机械臂角度控制 · dev9')
        self.root.geometry('1150x900');self.root.minsize(1000,820)
        self.root.option_add('*Font',('Microsoft YaHei UI',11))
        self.root.configure(bg='#edf2f6')
        style=ttk.Style(self.root);style.theme_use('clam')
        style.configure('TFrame',background='#edf2f6');style.configure('TLabel',background='#edf2f6',foreground='#213f57')
        style.configure('TCheckbutton',background='#edf2f6');style.configure('TButton',padding=(10,7))
        style.configure('Go.TButton',background='#116d83',foreground='white')
        body=ttk.Frame(self.root,padding=16);body.pack(fill='both',expand=True)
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
        self.disconnect_button=ttk.Button(bar,text='断开并释放端口',command=self.disconnect);self.disconnect_button.pack(side='left')
        self.stop_button=tk.Button(bar,text='停止  [空格 / Esc]',command=self.stop,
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
        ttk.Label(settings,text='关节速度上限 °/秒').pack(side='left');ttk.Entry(settings,textvariable=self.speed,width=10).pack(side='left',padx=(5,14))
        ttk.Label(settings,text='加速度原始值 1–20').pack(side='left');ttk.Entry(settings,textvariable=self.acceleration,width=6).pack(side='left',padx=5)
        ttk.Label(settings,text='非TCP mm/s；复位另用低速参数',font=('Microsoft YaHei UI',10)).pack(side='right')
        self.notebook=ttk.Notebook(body);self.notebook.pack(fill='x')
        joint_tab=ttk.Frame(self.notebook,padding=8)
        self.tool_tab=ttk.Frame(self.notebook,padding=8)
        self.notebook.add(joint_tab,text='关节角度 / tick')
        self.notebook.add(self.tool_tab,text='工具坐标 / 固定TCP')
        table=ttk.Frame(joint_tab);table.pack(fill='x')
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
        ttk.Label(joint_tab,textvariable=self.follower,font=('Microsoft YaHei UI',10)).pack(anchor='w',pady=(10,14))
        actions=ttk.Frame(joint_tab);actions.pack(fill='x')
        self.pose_button=ttk.Button(actions,text='多关节同步移动',style='Go.TButton',command=self.move_pose);self.pose_button.pack(side='left')
        self.fill_button=ttk.Button(actions,text='填入当前位置',command=self.fill);self.fill_button.pack(side='left',padx=8)
        self.save_button=ttk.Button(actions,text='保存输入为安全姿态',command=self.save_safe);self.save_button.pack(side='left')
        self.reset_button=ttk.Button(actions,text='确认并低速复位',command=self.reset);self.reset_button.pack(side='right')
        self.build_tool_tab()
        self.safe_text=tk.StringVar();ttk.Label(joint_tab,textvariable=self.safe_text,wraplength=1030,font=('Microsoft YaHei UI',10)).pack(anchor='w',pady=(12,5))
        lower=ttk.Frame(joint_tab);lower.pack(fill='x',pady=(2,10))
        self.default_button=ttk.Button(lower,text='安全姿态设为原HOME',command=self.use_home);self.default_button.pack(side='left')
        self.error_kind=tk.StringVar(value='timeout')
        ttk.Label(lower,text='Mock异常').pack(side='left',padx=(20,5))
        self.error_box=ttk.Combobox(lower,textvariable=self.error_kind,state='readonly',values=('timeout','disconnect','servo_error','arrival_timeout','stale'),width=16)
        self.error_box.pack(side='left')
        self.inject_button=ttk.Button(lower,text='注入下一次动作',command=lambda:self.invoke(lambda:self.controller.inject_error(self.error_kind.get())))
        self.inject_button.pack(side='left',padx=6)
        self.state_text=tk.StringVar(value='未连接；没有后台串口读取。')
        ttk.Label(body,textvariable=self.state_text,font=('Microsoft YaHei UI',10)).pack(anchor='w',pady=(4,7))
        self.log=tk.Text(body,height=4,wrap='word',relief='flat',bg='white',fg='#213f57',state='disabled')
        self.log.pack(fill='both',expand=True)
        self.root.bind('<Escape>',self.stop)
        self.root.bind('<space>',self.stop)
        self.root.bind('<ButtonRelease-1>',self.release_tool,add='+')
        self.root.bind('<FocusOut>',self.cancel_tool,add='+')
        self.root.bind('<Unmap>',self.cancel_tool,add='+')
        self.notebook.bind('<<NotebookTabChanged>>',self.tool_tab_changed)
        # Stop keys must precede ttk class bindings (Space can otherwise invoke a button).
        stop_tag='ToolStop'+str(id(self))
        self.root.bind_class(stop_tag,'<Escape>',self.stop)
        self.root.bind_class(stop_tag,'<space>',self.stop)
        def bind_stop_first(widget):
            widget.bindtags((stop_tag,)+widget.bindtags())
            for child in widget.winfo_children():bind_stop_first(child)
        bind_stop_first(self.root)
        self.root.protocol('WM_DELETE_WINDOW',lambda:self.disconnect(close_window=True))
        self.poll()

    def build_tool_tab(self):
        tab=self.tool_tab
        self.tool_description=tk.StringVar(value=TOOL_DESCRIPTION)
        ttk.Label(tab,textvariable=self.tool_description,wraplength=1030).pack(anchor='w')
        ttk.Label(tab,text='工具自身方向：+X 前 / +Y 左 / +Z 上；+T 张开（角度°，不是增加编码器tick）。').pack(anchor='w',pady=4)
        self.tool_status=tk.StringVar()
        ttk.Label(tab,textvariable=self.tool_status,wraplength=1030).pack(anchor='w',pady=4)
        row=ttk.Frame(tab);row.pack(fill='x',pady=4)
        self.tool_calibration_summary=tk.StringVar(value='运动模型：已确认CAD固定TCP；实机编码器映射待验收。')
        ttk.Label(row,textvariable=self.tool_calibration_summary,wraplength=860).pack(side='left',fill='x',expand=True)
        self.tool_calibration_button=ttk.Button(row,text='旧HOME资料',command=self.load_tool_calibration)
        self.tool_calibration_button.pack(side='right')
        self.cad_tcp_button=ttk.Button(row,text='CAD固定TCP坐标',command=self.show_cad_tcp)
        self.cad_tcp_button.pack(side='right',padx=4)
        ttk.Label(tab,text='XYZ：位置优先、保持俯仰，偏航随底座变化。按住持续、松开停止；实机XYZ待编码器映射及同步轨迹验收。',wraplength=1030).pack(anchor='w',pady=4)
        row=ttk.Frame(tab);row.pack(fill='x',pady=6)
        self.tool_inputs={}
        for axis in ('X','Y','Z'):
            ttk.Label(row,text='d'+axis.lower()+' mm').pack(side='left',padx=(0,4))
            value=tk.StringVar(value='0');self.tool_inputs[axis]=value
            ttk.Entry(row,textvariable=value,width=8).pack(side='left',padx=(0,12))
        self.tool_preview_button=ttk.Button(row,text='预览增量',command=self.preview_tool);self.tool_preview_button.pack(side='left',padx=4)
        self.tool_move_button=ttk.Button(row,text='执行增量',command=self.move_tool);self.tool_move_button.pack(side='left',padx=4)
        row=ttk.Frame(tab);row.pack(fill='x',pady=6)
        self.tool_gripper_delta=tk.StringVar(value='1')
        ttk.Label(row,text='独立T增量 °（正数张开）').pack(side='left')
        ttk.Entry(row,textvariable=self.tool_gripper_delta,width=8).pack(side='left',padx=8)
        self.tool_gripper_button=ttk.Button(row,text='执行T增量',command=self.move_tool_gripper);self.tool_gripper_button.pack(side='left')
        hold=ttk.Frame(tab);hold.pack(fill='x',pady=6)
        self.tool_hold_buttons={}
        for index,(axis,positive,negative) in enumerate((('X','前','后'),('Y','左','右'),('Z','上','下'),('T','张开','闭合'))):
            for column,(direction,label) in enumerate(((1,positive),(-1,negative))):
                button=ttk.Button(hold,text=f'按住 {axis}{"+" if direction>0 else "−"} {label}')
                button.grid(row=column,column=index,padx=5,pady=3,sticky='ew')
                button.bind('<ButtonPress-1>',lambda e,a=axis,d=direction:self.press_tool(a,d))
                button.bind('<ButtonRelease-1>',self.release_tool)
                button.bind('<Leave>',self.cancel_tool)
                self.tool_hold_buttons[axis,direction]=button
            hold.columnconfigure(index,weight=1)
        self.tool_preview=tk.Text(tab,height=3,wrap='word',state='disabled',font=('Consolas',10))
        self.tool_preview.pack(fill='x',pady=4)

    @staticmethod
    def finite_value(raw,label):
        try:value=float(raw)
        except (ValueError,TypeError):raise ValueError(label+'必须是数字。') from None
        if not math.isfinite(value):raise ValueError(label+'必须是有限数值，不能是NaN或Infinity。')
        return value

    def load_tool_calibration(self):
        path=filedialog.askopenfilename(parent=self.root,title='载入固定TCP离线资料',
                                        filetypes=[('JSON records','*.json')])
        if not path:return
        def action():
            report=self.controller.load_tcp_calibration(path)
            self.tool_calibration_summary.set(report['calibration_summary'])
            self.tool_preview.configure(state='normal');self.tool_preview.delete('1.0','end')
            self.tool_preview.insert('1.0',json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
            self.tool_preview.configure(state='disabled')
            return report
        return self.invoke(action)

    def show_cad_tcp(self):
        from .cad_tcp import report
        def action():
            pose=report()
            x,y,z=pose['position_B_mm']
            messagebox.showinfo('CAD固定TCP（离线）',
                f'CAD装配姿态：X={x:.3f}，Y={y:.3f}，Z={z:.3f} mm\n\n'
                '基座原点：底座回转轴与肩轴高度平面的交点。\n'
                '固定虚拟TCP：本体前固定铰轴中点向前延伸42.6 mm。\n'
                '夹爪张合不改变此点；不要求相机或原HOME开度。\n\n'
                '这里显示CAD计算坐标，尚未映射实机编码器。\n'
                '当前Mock工具控制已使用此CAD几何；编码器映射仅用于仿真。',parent=self.root)
            return pose
        return self.invoke(action)

    def tool_delta(self):
        return [self.finite_value(self.tool_inputs[axis].get(),'d'+axis.lower()+' mm') for axis in ('X','Y','Z')]

    def require_tool(self,axis='X'):
        if (self.controller.phase!='ready' or self.controller.driver is None or self.controller.failure is not None
                or self.controller.stop_pending or self.controller.closing or self.tool_held is not None):
            raise RuntimeError('当前状态不允许工具运动；请先连接并等待停止完成。')
        if axis!='T':
            if self.controller.mode=='hardware' and not self.controller.config.get('encoder_mapping'):
                raise RuntimeError('encoder_mapping_unverified：需要实际测量的四轴映射记录。')
            info=self.controller.tool_info()
            if not info['enabled']:raise RuntimeError(str(info['reason']))

    def preview_tool(self):
        self.tool_preview.configure(state='normal');self.tool_preview.delete('1.0','end');self.tool_preview.configure(state='disabled')
        def action():
            self.require_tool()
            plan=self.controller.preview_tool(self.tool_delta())
            self.tool_preview.configure(state='normal')
            requested=', '.join(f'{v:.2f}' for v in plan['requested_position_mm'])
            actual=', '.join(f'{v:.2f}' for v in plan['actual_position_mm'])
            self.tool_preview.insert('1.0',
                f'基座系目标位置 (mm)：{requested}\n'
                f'量化后模拟位置 (mm)：{actual}\n'
                f"位置误差：{plan['position_error_mm']:.3f} mm；仅预览，未发送动作。")
            self.tool_preview.configure(state='disabled')
            return plan
        return self.invoke(action)

    def watch_tool(self,future):
        if future is not None:self.tool_futures.append(future)
        return future

    def move_tool(self):
        def action():
            self.require_tool()
            return self.watch_tool(self.controller.move_tool(self.tool_delta(),**self.parameters()))
        return self.invoke(action)

    def move_tool_gripper(self):
        def action():
            self.require_tool('T')
            delta=self.finite_value(self.tool_gripper_delta.get(),'T增量°')
            return self.watch_tool(self.controller.move_gripper_tool(delta,**self.parameters()))
        return self.invoke(action)

    def press_tool(self,axis,direction):
        if self.tool_pointer_down:return 'break'
        self.tool_pointer_down=True
        def action():
            self.require_tool(axis)
            parameters=self.parameters()
            self.tool_held=(axis,direction)
            try:return self.watch_tool(self.controller.tool_press(axis,direction,**parameters))
            except Exception:
                self.cancel_tool()
                raise
        self.invoke(action)
        return 'break'

    def cancel_tool(self,event=None):
        if self.tool_held is None:return None
        self.tool_held=None
        def action():
            try:return self.watch_tool(self.controller.tool_release())
            except Exception:
                self.controller.stop()
                raise
        return self.invoke(action)

    def release_tool(self,event=None):
        self.cancel_tool()
        self.tool_pointer_down=False
        return 'break'

    def tool_tab_changed(self,event=None):
        if self.notebook.select()!=str(self.tool_tab):self.cancel_tool()

    def stop(self,event=None):
        if self.tool_held is not None:self.cancel_tool()
        else:self.invoke(self.controller.stop)
        return 'break'

    def disconnect(self,*,close_window=False):
        self.cancel_tool()
        return self.invoke(lambda:self.controller.disconnect(close_window=close_window))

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

    def parameters(self):
        speed=self.finite_value(self.speed.get(),'速度°/秒')
        try:acceleration=int(self.acceleration.get())
        except ValueError:raise ValueError('加速度原始值必须是1–20的整数。') from None
        if not 1<=acceleration<=20:raise ValueError('加速度原始值必须是1–20的整数。')
        return dict(speed_deg_s=speed,acceleration_raw=acceleration)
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
        pending=self.tool_futures;self.tool_futures=[]
        for future in pending:
            if future.done():self.invoke(future.result)
            else:self.tool_futures.append(future)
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
                f"    {'Mock插值，非实机动力学' if self.controller.mode=='mock' else self.controller.config['identity']['firmware']}")
        phase=self.controller.phase;ready=phase=='ready' and failure is None and not self.controller.stop_pending
        info=self.controller.tool_info()
        self.tool_calibration_summary.set(info.get('calibration_summary',
            '运动模型：CAD名义几何，编码器映射仅用于仿真；实机XYZ不可用。'))
        reason=str(info['reason']) if not info['enabled'] else '可用'
        mapping_available = self.controller.mode=='mock' or bool(self.controller.config.get('encoder_mapping'))
        if not mapping_available:
            reason='encoder_mapping_unverified：需要实际测量的四轴映射记录。'
        self.tool_description.set(TOOL_DESCRIPTION)
        position=info.get('position_mm')
        position_text=', '.join(f'{v:.2f}' for v in position) if position is not None else '无有效反馈'
        pitch=info.get('pitch_deg')
        pitch_text=f'{pitch:.2f}' if pitch is not None else '—'
        t_angle=info.get('gripper',{}).get('angle_deg')
        t_text=f'{t_angle:.2f}' if t_angle is not None else '—'
        self.tool_status.set(f"{'CAD仿真' if self.controller.mode=='mock' else '实机'} · XYZ：{reason}；基座系位置 mm：{position_text}；俯仰 °：{pitch_text}；夹爪角 °：{t_text}")
        tool_ready=ready and self.controller.driver is not None and not self.controller.closing and self.tool_held is None
        xyz_ready=tool_ready and mapping_available and info['enabled']
        for button in (self.tool_preview_button,self.tool_move_button):button.configure(state='normal' if xyz_ready else 'disabled')
        self.tool_gripper_button.configure(state='normal' if tool_ready else 'disabled')
        for (axis,direction),button in self.tool_hold_buttons.items():
            button.configure(state='normal' if (tool_ready if axis=='T' else xyz_ready) else 'disabled')
        if self.tool_held is not None and (failure is not None or self.controller.stop_pending or self.controller.closing
                or self.controller.driver is None or phase in ('idle','fault','disconnecting')
                or (self.tool_held[0]!='T' and (not mapping_available or not info['enabled']))):
            self.cancel_tool()
        for button in self.axis_buttons+[self.pose_button,self.reset_button,self.fill_button]:button.configure(state='normal' if ready else 'disabled')
        self.connect_button.configure(state='normal' if phase in ('idle','fault') and self.controller.driver is None else 'disabled')
        self.disconnect_button.configure(state='normal' if self.controller.driver is not None and not self.controller.closing else 'disabled')
        self.mode_box.configure(state='readonly' if phase in ('idle','fault') and self.controller.driver is None else 'disabled')
        for button in (self.save_button,self.default_button):button.configure(state='normal' if phase in ('idle','ready') else 'disabled')
        self.inject_button.configure(state='normal' if ready and self.controller.mode=='mock' else 'disabled')
        self.safe_text.set(self.safe_description())
        self.root.after(100,self.poll)

    def run(self):self.root.mainloop()
