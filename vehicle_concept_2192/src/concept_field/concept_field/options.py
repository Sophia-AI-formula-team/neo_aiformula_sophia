"""实时面板内调参，不启动进程、不直接控制电机。"""
import json, os
from pathlib import Path
from PyQt5 import QtCore as C,QtWidgets as W
from concept_control_gate.session import Settings

class Options(W.QDialog):
    def __init__(self,parent,s):
        super().__init__(parent)
        self.setWindowTitle('本车参数')
        self.resize(700,420)
        self.values={}
        self.active=s
        self.setStyleSheet("""
          QLabel{font-size:15px}
          QDoubleSpinBox{font-size:18px;font-weight:600;background:#1c364e;padding:8px;border:1px solid #35536a;border-radius:7px}
          QDoubleSpinBox:focus{border:1px solid #63ebc4}
          QCheckBox{font-size:15px} QPushButton{font-size:15px;padding:6px 14px}
          QPushButton#save{background:#5de0b9;color:#062920}
        """)
        main=W.QVBoxLayout(self)
        main.setContentsMargins(20,15,20,15);main.setSpacing(10)
        title=W.QLabel('速度上限与车辆响应')
        title.setStyleSheet('font-size:20px;color:#68e7c4;font-weight:700')
        main.addWidget(title)
        grid=W.QGridLayout();grid.setSpacing(10);main.addLayout(grid)
        for i,(key,text,lo,hi,unit) in enumerate([
            ('first','首圈上限',.8,5.,'m/s'),('flying','飞驰上限',.8,5.,'m/s'),
            ('start','起步下限',0.,5.,'m/s'),('sustain','维持下限',0.,5.,'m/s'),
            ('direct_max','直控转向上限',.01,1.675,'rad/s'),('lya_max','LYA 转向上限',.01,1.675,'rad/s'),
            ('lock','连续零锁停',.1,60.,'s'),('recover','停稳后复查',.1,90.,'s')]):
            x=W.QDoubleSpinBox()
            x.setDecimals(3 if key.endswith('_max') else 2);x.setRange(lo,hi)
            x.setButtonSymbols(W.QAbstractSpinBox.NoButtons);x.setSuffix(' '+unit)
            x.setSingleStep(.5 if unit=='s' else .05)
            if lo==0:x.setSpecialValueText('待实测')
            x.setMinimumWidth(154);x.setValue(getattr(s,key))
            self.values[key]=x
            grid.addWidget(W.QLabel(text),i//2,2*(i%2));grid.addWidget(x,i//2,2*(i%2)+1)
        self.lateral=W.QCheckBox('额外横移修正');self.lateral.setChecked(s.lateral);main.addWidget(self.lateral)
        self.message=W.QLabel('关闭横移修正仍保留试车、抓地和制动。转向填写请求上限，实际按车况收窄。')
        self.message.setWordWrap(True)
        self.message.setStyleSheet('color:#acc6db');main.addWidget(self.message)
        row=W.QHBoxLayout();main.addLayout(row)
        for name,fn in [('读取实测值',self.load),('手柄测下限',self.measure),('取消',self.reject),('应用并暂停自动',self.save)]:
            b=W.QPushButton(name);b.setAutoDefault(False)
            b.clicked.connect(fn);row.addWidget(b)
            if name=='手柄测下限':row.addStretch()
            if fn==self.save:b.setObjectName('save')
    def load(self):
        try:
            pair=self.parent().status.get('floor_probe') or {}
            if not pair.get('sustain'):
                folder=Path(os.environ.get('CONCEPT_FIELD_HOME', str(Path.home()/'concept-field')))
                pair=json.loads((folder/'measured219.json').read_text('utf8'))
            for k in ('start','sustain'):self.values[k].setValue(float(pair[k]))
            self.message.setText('已读入起步和维持下限，确认后点应用。')
        except (ValueError,TypeError,OSError,KeyError):
            self.message.setText('尚无完整测量。点「手柄测下限」，按主界面的提示测量。')
    def measure(self):
        self.apply(True)
    def save(self):
        self.apply(False)
    def apply(self,measure):
        vals={k:v.value() for k,v in self.values.items()}
        if measure:vals.update(start=0.,sustain=0.)
        try:s=Settings(controller=self.active.controller,measure_only=measure,lateral=self.lateral.isChecked(),**vals)
        except ValueError as e:self.message.setText(str(e));return
        if self.parent().configure(s):self.accept()
        else:self.message.setText('请松开手柄，等待控制器连接后再应用。')
