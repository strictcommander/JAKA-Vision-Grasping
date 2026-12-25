"""抓球窗口的玻璃外观。按钮、滑块和开关保留 Tk 原生控件及事件。"""

from functools import lru_cache
import tkinter as tk
from tkinter import font as tkfont

from PIL import Image, ImageColor, ImageDraw, ImageFilter, ImageTk


BG, PANEL, WHITE = "#dceafb", "#f6faff", "#ffffff"
INK, MUTED = "#14223a", "#53657c"
BLUE, GREEN, RED, GOLD = "#0069df", "#007653", "#d72b37", "#885008"
TINT, LINE = "#e1eeff", "#d8e3f0"
FONT = "Microsoft YaHei UI"


def _mix(a, b, t):
    return tuple(round(x+(y-x)*t) for x,y in zip(ImageColor.getrgb(a), ImageColor.getrgb(b)))


def _gradient(size, stops):
    w,h = size
    strip = Image.new("RGB", (1,h))
    for (y0,a),(y1,b) in zip(stops,stops[1:]):
        low, high = round(y0*(h-1)), round(y1*(h-1))
        for y in range(low, high+1):
            strip.putpixel((0,y), _mix(a,b,(y-low)/max(1,high-low)))
    return strip.resize((w,h))


def _round(size, radius):
    # 只对小块圆角超采样，宽屏窗口也无需建立多倍大小的整窗位图。
    w,h = size
    r = min(radius,w//2,h//2)
    mask = Image.new("L", size, 255)
    if r < 1:
        return mask
    disc = Image.new("L",(8*r,8*r))
    ImageDraw.Draw(disc).ellipse((0,0,8*r-1,8*r-1),fill=255)
    disc = disc.resize((2*r,2*r),Image.Resampling.LANCZOS)
    for x,y in ((0,0),(1,0),(0,1),(1,1)):
        mask.paste(disc.crop((x*r,y*r,(x+1)*r,(y+1)*r)),(x*(w-r),y*(h-r)))
    return mask


def _photo(widget, image):
    art = ImageTk.PhotoImage(image,master=widget)
    widget.configure(image=art)
    widget.art = art


def rounded_frame(parent, color, radius):
    """内嵌区只绘制四个圆角，不反复复制整张相机画面。"""
    frame = tk.Frame(parent,bg=color)
    r = radius
    size = (2*r,2*r)
    image = Image.new("RGB",size,parent["bg"])
    image.paste(color,(0,0,*size),_round(size,r))
    for x,y,anchor in ((0,0,"nw"),(1,0,"ne"),(0,1,"sw"),(1,1,"se")):
        corner = tk.Label(frame,bd=0,highlightthickness=0)
        _photo(corner,image.crop((x*r,y*r,(x+1)*r,(y+1)*r)))
        corner.place(relx=x,rely=y,anchor=anchor)
    return frame


class GlassDesk:
    """让各面板共用同一张背景，只在窗口几何变化时重新合成磨砂边缘。"""

    def __init__(self, root, p):
        self.root, self.p = root, p
        self.wall = tk.Label(root,bd=0,highlightthickness=0,bg=BG)
        self.wall.place(x=0,y=0,relwidth=1,relheight=1)
        self.wall.lower()
        self.layers = []
        self.size = None
        self.pending = None
        self.wall.bind("<Configure>", self._schedule)

    def panel(self, radius=23):
        frame = tk.Frame(self.root,bg=PANEL)
        layer = tk.Label(frame,bd=0,highlightthickness=0,bg=PANEL)
        layer.place(x=0,y=0,relwidth=1,relheight=1)
        self.layers.append((frame, layer, self.p(radius)))
        frame.bind("<Configure>", self._schedule)
        return frame

    def _schedule(self, event):
        if self.pending is None:
            self.pending = self.wall.after(35,self._render)

    def _render(self):
        self.pending = None
        size = self.root.winfo_width(), self.root.winfo_height()
        if min(size) < 2:
            return
        resized = size != self.size
        if resized:
            self.size = size
            # 低频色带在小图中虚化，面板边缘取自下方的同一位置。
            sky = _gradient((480,300),[(0,"#c7e6ff"),(.6,"#e1eafa"),(1,"#c5d9f4")])
            d = ImageDraw.Draw(sky)
            d.ellipse((-190,32,194,314),fill="#a0c9fb")
            d.ellipse((230,-100,565,215),fill="#c2bafa")
            d.ellipse((76,-270,396,124),fill="#e6f7ff")
            d.ellipse((245,115,560,545),fill="#a8e3f3")
            d.ellipse((-50,200,318,500),fill="#d3d1fc")
            d.arc((-70,-174,416,283),10,165,fill="#fbfaff",width=16)
            self.wallpaper = sky.filter(ImageFilter.GaussianBlur(14)).resize(size,Image.Resampling.BILINEAR)
            _photo(self.wall,self.wallpaper)
        for frame,layer,r in self.layers:
            x,y,w,h = frame.winfo_x(),frame.winfo_y(),frame.winfo_width(),frame.winfo_height()
            if min(w,h) < 2*r or (not resized and getattr(layer,"box",None)==(x,y,w,h)):
                continue
            layer.box = x,y,w,h
            bg = self.wallpaper.crop((x,y,x+w,y+h))
            edge = max(1,self.p(1))
            shade = max(2,self.p(4))
            mask = _round((w,h-shade),r)
            shadow = Image.new("L",(w,h))
            shadow.paste(mask,(0,shade//2))
            bg.paste("#627fa9",(0,0,w,h),shadow.filter(ImageFilter.GaussianBlur(shade*.65)).point(lambda a:a*.24))
            rim = _gradient(mask.size,[(0,WHITE),(.58,"#f6fcff"),(1,"#dae8f6")])
            bg.paste(rim,(0,0),mask)
            inside = (w-2*edge,h-shade-2*edge)
            frost = Image.blend(self.wallpaper.crop((x,y,x+inside[0],y+inside[1])),
                                Image.new("RGB",inside,PANEL),.76)
            bg.paste(frost,(edge,edge),_round(inside,r-edge))
            pad = self.p(3)
            box = pad,pad,w-pad,h-shade-pad
            bg.paste(PANEL,box,_round((w-2*pad,h-shade-2*pad),r-pad))
            _photo(layer,bg)


@lru_cache(maxsize=96)
def _capsule(w,h,base,tone,disabled,hover,pressed):
    """玻璃胶囊的高光、下沿反光与接触阴影。"""
    if disabled:
        colors = ("#fff1ef","#fbe3e2","#fae5e3") if tone=="#f8e8e6" else ("#eef3fa","#e3ebf5","#e9eff5")
        border, shadow = "#dde6ef", "#94a5b8"
    elif tone == RED:
        colors = ("#ff605e","#e92b39","#f43a43")
        border, shadow = "#d92532", "#e4343f"
    elif tone == BLUE:
        colors = ("#349cff","#0074ed","#1083f9")
        border, shadow = "#1479e6", "#1b73de"
    else:
        colors = ("#f7fcff","#e4f0ff","#ebf5ff")
        border, shadow = "#c6dcf4", "#698bb7"
    out = Image.new("RGB",(w,h),base)
    lift = max(2,round(h*.09))
    edge = max(1,round(h/41))
    y = edge + (lift//2 if pressed else 0)
    body = w-2*lift,h-lift-edge
    mask = _round(body,h)
    shade = Image.new("L",out.size)
    shade.paste(mask,(lift,lift))
    out.paste(shadow,(0,0,w,h),shade.filter(ImageFilter.GaussianBlur(lift*.7)).point(lambda a:a*(.14 if disabled else .31)))
    out.paste(border,(lift,y,w-lift,y+body[1]),mask)
    inner = body[0]-edge*2,body[1]-edge*2
    gloss = _gradient(inner,[(0,colors[0]),(.58,colors[1]),(1,colors[2])])
    # 用斜向分布的边缘反光表现弧度，中央给文字留出稳定的对比度。
    glint = Image.new("L",inner)
    pen = ImageDraw.Draw(glint)
    for i in range(4*edge):
        pen.rounded_rectangle((i,i,inner[0]-1-i,inner[1]-1-i),
                              radius=inner[1]//2,outline=round(175*(1-i/(4*edge))**3))
    ramp = Image.linear_gradient("L").rotate(55).crop((40,40,216,216)).resize(inner)
    gloss.paste(WHITE,(0,0,*inner),Image.composite(glint,glint.point(lambda a:a*.25),ramp))
    if not disabled and (pressed or hover):
        gloss = Image.blend(gloss,Image.new("RGB",inner,"#174981" if pressed else WHITE),.18 if pressed else .11)
    out.paste(gloss,(lift+edge,y+edge),_round(inner,h))
    return out


class GlassButton(tk.Button):
    def __init__(self, parent, title, command, p, primary=False, *, size=15, padx=14, pady=9):
        self.tone = BLUE if primary else TINT
        self.hover = self.pressed = False
        self.look = None
        font = tkfont.Font(root=parent,family=FONT,size=-p(size),weight="bold")
        self.typeface = font
        self.gutter = p(padx)*2
        self.base = parent["bg"]
        fg = WHITE if primary else BLUE
        # 明确指定像素尺寸，避免背景图在填满父容器时反过来改变布局。
        self.art = tk.PhotoImage(master=parent,width=1,height=1)
        super().__init__(parent,text=title,command=command,image=self.art,compound="center",
            width=font.measure(title)+self.gutter,height=font.metrics("linespace")+2*p(pady),
            fg=fg,activeforeground=fg,disabledforeground="#677991",font=font,
            relief="flat",overrelief="flat",bg=self.base,activebackground=self.base,
            bd=0,padx=0,pady=0,highlightthickness=0,takefocus=False,cursor="hand2")
        # Windows 的 Tk 对禁用图片强制套点阵，独立的只读文字层用于保持可读性。
        self.inactive = tk.Label(self,bd=0,highlightthickness=0,bg=self.base,
                                 compound="center",font=font,cursor="arrow",takefocus=False)
        self.bind("<Configure>",self._paint)
        self.bind("<Enter>",self._pointer)
        self.bind("<Leave>",self._pointer)
        self.bind("<ButtonPress-1>",self._pointer)
        self.bind("<ButtonRelease-1>",self._pointer)

    def _pointer(self,event):
        if event.type == tk.EventType.Enter:
            self.hover = True
        elif event.type == tk.EventType.Leave:
            self.hover = False
        else:
            self.pressed = event.type == tk.EventType.ButtonPress
        self._paint()

    def configure(self, cnf=None, **kw):
        if not kw:
            return super().configure(cnf)
        if "bg" in kw:
            self.tone = kw.pop("bg")
        if "fg" in kw:
            kw["activeforeground"] = kw["fg"]
        if "text" in kw:
            kw["width"] = self.typeface.measure(kw["text"])+self.gutter
            self.inactive.configure(text=kw["text"])
        if kw:
            super().configure(cnf,**kw)
        self._paint()

    config = configure

    def _paint(self, event=None):
        w,h = self.winfo_width(),self.winfo_height()
        disabled = self["state"] == "disabled"
        look = (w,h,self.base,self.tone,disabled,self.hover and not disabled,
                self.pressed and self.hover and not disabled)
        if w < 16 or h < 14 or self.look == look:
            return
        self.look = look
        art = ImageTk.PhotoImage(_capsule(*look),master=self)
        super().configure(image=art)
        if disabled:
            self.pressed = self.hover = False
            self.inactive.configure(image=art,text=self["text"],fg=self["disabledforeground"])
            self.inactive.place(x=0,y=0,relwidth=1,relheight=1)
        else:
            self.inactive.place_forget()
            self.inactive.configure(image="")
        self.art = art


class GlassScale(tk.Scale):
    """外层只画轨道和透镜，坐标、步长、键盘和拖动继续由原生 Scale 处理。"""

    def __init__(self, parent, p, variable, **options):
        super().__init__(parent,orient="horizontal",variable=variable,showvalue=False,
            highlightthickness=0,bd=0,relief="flat",bg=parent["bg"],width=p(21),
            length=p(65),sliderlength=p(29),sliderrelief="flat",**options)
        self.p = p
        self.variable = variable
        self.face = tk.Label(self,bg=parent["bg"],bd=0,highlightthickness=0,takefocus=0)
        self.face.place(x=0,y=0,relwidth=1,relheight=1)
        self.dragging = self.hover = False
        self.look = None
        self.face.bind("<Configure>",self._paint)
        for seq in ("<Enter>","<Motion>","<Leave>","<ButtonPress>","<ButtonRelease>"):
            self.face.bind(seq,self._pass_event)
        self.bind("<FocusIn>",self._paint)
        self.bind("<FocusOut>",self._paint)
        self.trace = variable.trace_add("write",self._paint)

    def destroy(self):
        self.variable.trace_remove("write",self.trace)
        super().destroy()

    def _pass_event(self,event):
        if event.type in (tk.EventType.ButtonPress,tk.EventType.ButtonRelease):
            pressed = event.type == tk.EventType.ButtonPress
            self.dragging = pressed and self["state"]!="disabled" and self.identify(event.x,event.y)=="slider"
            seq = f"<{'ButtonPress' if pressed else 'ButtonRelease'}-{event.num}>"
            self._paint()
        else:
            seq = f"<{event.type.name}>"
            hover = event.type != tk.EventType.Leave and self.identify(event.x,event.y)=="slider"
            if self.hover != hover:
                self.hover = hover
                self._paint()
        self.event_generate(seq,x=event.x,y=event.y,state=event.state)

    def configure(self, cnf=None, **kw):
        if not kw:
            return super().configure(cnf)
        super().configure(cnf,**kw)
        self._paint()

    config = configure

    def _paint(self,*_):
        p = self.p
        w,h = self.winfo_width(),self.winfo_height()
        if w < p(30) or h < p(12):
            return
        off = self["state"]=="disabled"
        x = self.coords(self.variable.get())[0]
        focused = self.focus_get() is self
        look = w,h,x,off,self.dragging,self.hover,focused
        if look == self.look:
            return
        self.look = look
        rail = max(3,p(5))
        end = p(5)
        img = Image.new("RGB",(w,h),self.master["bg"])
        track = _gradient((w-2*end,rail),[(0,"#b8c9dd"),(1,"#dde7f1")])
        track.paste("#a7b6c8" if off else "#087ffc",(0,0,x-end,rail))
        img.paste(track,(end,(h-rail)//2),_round(track.size,rail))
        tw = self.cget("sliderlength")
        th = p(19 if self.dragging else 17 if self.hover and not off else 16)
        left,top = x-tw//2,(h-th)//2
        mask = _round((tw,th),th)
        # 采样滑块下方的真实轨道，放大后透过玻璃；按住时增加透光率。
        tint = img.crop((x-tw//3,h//2-th//3,x+tw//3,h//2+th//3))
        shadow = Image.new("L",img.size)
        shadow.paste(mask,(left,top+p(1)))
        img.paste("#305782",(0,0,w,h),shadow.filter(ImageFilter.GaussianBlur(p(2))).point(lambda a:a*.4))
        img.paste(BLUE if focused or self.dragging else "#bccfe3",(left,top,left+tw,top+th),mask)
        edge = max(1,p(1))
        size = tw-2*edge,th-2*edge
        glass = _gradient(size,[(0,WHITE),(.42,"#fcfdff"),(.85,"#e7f1fd"),(1,WHITE)])
        glass = Image.blend(glass,tint.resize(size).filter(ImageFilter.GaussianBlur(p(2))),
                            .63 if self.dragging else .35 if self.hover else .18)
        ImageDraw.Draw(glass).arc((0,0,size[0]-1,size[1]-1),205,318,fill=WHITE,width=edge)
        img.paste(glass,(left+edge,top+edge),_round(size,th))
        cursor = "arrow" if off else "hand2"
        if self.face["cursor"]!=cursor:
            self.face.config(cursor=cursor)
        if getattr(self.face,"art",None) and self.face.art.width()==w and self.face.art.height()==h:
            self.face.art.paste(img)
        else:
            _photo(self.face,img)


def check(parent, p, text, variable, command, *, safety=False):
    """加速度使用拨动开关，安全确认保持方形勾选语义。"""
    bg = parent["bg"]
    def indicator(on):
        w,h = (22,22) if safety else (34,20)
        img = Image.new("RGB",((w+7)*4,h*4),bg)
        d = ImageDraw.Draw(img)
        if safety:
            d.rounded_rectangle((2,2,85,85),radius=24,fill=BLUE if on else WHITE,
                                outline=BLUE if on else "#bc975d",width=5)
            if on:
                d.line([(21,43),(38,60),(68,26)],fill=WHITE,width=9,joint="curve")
        else:
            d.rounded_rectangle((0,0,135,79),radius=40,fill="#29ba64" if on else "#aebed1")
            x = 64 if on else 8
            d.ellipse((x,10,x+63,75),fill="#628881" if on else "#8494a8")
            d.ellipse((x,7,x+63,70),fill=WHITE)
        return ImageTk.PhotoImage(img.resize((p(w+7),p(h)),Image.Resampling.LANCZOS),master=parent)
    off,on = indicator(False),indicator(True)
    fg = "#744407" if safety else INK
    button = tk.Checkbutton(parent,variable=variable,command=command,text=text,
        font=(FONT,-p(14 if safety else 13),"bold"),image=off,selectimage=on,
        indicatoron=False,compound="left",anchor="w",justify="left",relief="flat",offrelief="flat",
        bd=0,highlightthickness=0,padx=0,pady=0,bg=bg,activebackground=bg,selectcolor=bg,
        fg=fg,activeforeground=fg,disabledforeground=MUTED,cursor="hand2")
    button.icons = off,on
    return button


def emblem(parent, key, size):
    """三种球的缝线、球色和程序标志。"""
    bg = parent["bg"]
    tile = Image.new("RGB",(120,120),bg)
    d = ImageDraw.Draw(tile)
    if key=="logo":
        for x,y,c in ((5,61,"#2988fa"),(62,61,"#29b590"),(34,5,"#ff9632")):
            d.ellipse((x,y,x+52,y+52),fill=c)
            d.ellipse((x+11,y+9,x+25,y+20),fill=_mix(c,WHITE,.65))
    else:
        light,dark = {"baseball":("#ffffff","#cfdced"),"tennis":("#e3fa73","#91c20e"),
                      "pingpong":("#ffcf65","#fe7916")}[key]
        sphere = _gradient(tile.size,[(0,light),(.72,dark),(1,light)])
        s = ImageDraw.Draw(sphere)
        if key=="baseball":
            for dx in (-68,84):
                s.ellipse((dx,-16,dx+104,138),outline="#e44543",width=6)
            for y in range(20,106,14):
                x = round(52*(1-((y-60)/77)**2)**.5)-16
                for a in (x,120-x):
                    s.line((a-6,y-4,a+5,y+3),fill="#d1353e",width=4)
            s.ellipse((3,3,116,116),outline="#adbed4",width=4)
        elif key=="tennis":
            s.ellipse((-69,-55,66,89),outline=WHITE,width=8)
            s.ellipse((53,36,186,186),outline=WHITE,width=8)
        else:
            s.ellipse((24,20,54,39),fill="#ffe7ab")
        tile.paste(sphere,(0,0),_round(tile.size,60))
    image = tile.resize((size,size),Image.Resampling.LANCZOS)
    label = tk.Label(parent,bg=bg,bd=0,highlightthickness=0)
    _photo(label,image)
    return label
