#version 440
layout(location=0) in vec2 qt_TexCoord0;
layout(location=0) out vec4 fragColor;
layout(std140,binding=0) uniform buf {
    mat4 qt_Matrix;
    float qt_Opacity;
    vec2 surface;
    vec4 area;
    vec4 coating;
    vec2 contact;
    float radius;
    float power;
    float frost;
    float push;
    float over;
    float glow;
} ub;
layout(binding=1) uniform sampler2D source;

vec4 under(vec2 p,vec2 d) {
    // 周围散射和中心透射同时采样。低散射时轨道刻度仍清晰可见。
    vec4 a=texture(source,p)*.28;
    a+=(texture(source,p+vec2(d.x,0))+texture(source,p-vec2(d.x,0))
       +texture(source,p+vec2(0,d.y))+texture(source,p-vec2(0,d.y)))*.10;
    a+=(texture(source,p+d*.79)+texture(source,p-d*.79)
       +texture(source,p+vec2(d.x,-d.y)*.79)+texture(source,p-vec2(d.x,-d.y)*.79))*.08;
    return a;
}
void main() {
    vec2 uv=qt_TexCoord0;
    vec2 b=ub.surface*.5;
    float r=min(ub.radius,min(b.x,b.y));
    vec2 p=(uv-.5)*ub.surface;
    vec2 q=abs(p)-b+vec2(r);
    float dist=r-length(max(q,vec2(0)))-min(max(q.x,q.y),0.);
    float aa=max(fwidth(dist),.43);
    float alpha=smoothstep(-aa*.55,aa*.65,dist);
    vec2 n=sign(p)*normalize(max(q,vec2(.00001)));
    if (max(q.x,q.y)<.001) n=(q.x>q.y?vec2(sign(p.x),0):vec2(0,sign(p.y)));
    float rim=clamp(1.-dist/max(.1,min(r*.73,11.)),0.,1.);
    float bend=rim*rim*(1.08-.08*rim);
    vec2 os=ub.area.zw/ub.surface;
    // 弧边的法线改变取样方向，接触时透镜曲率与透光率连续变化。
    vec2 lens=uv-(n*min(12.,r)*.68*bend+p*min(.21,ub.push*.18))*ub.power/ub.surface;
    vec2 pos=ub.area.xy+lens*ub.area.zw;
    vec4 scene=under(pos,os*ub.frost*(1.-.88*bend));
    vec3 col=scene.rgb+(1.-scene.a)*vec3(.93,.966,1.);
    vec2 light=normalize(vec2(-.53,-.85)+.55*(ub.contact-.5));
    float reflection=pow(abs(dot(n,light)),4.);
    float edge=exp(-pow(max(dist,0.)/1.15,2.));
    float accent=exp(-pow((dist-2.2)/2.,2.));
    float halo=exp(-length((uv-ub.contact)*ub.surface)/max(22.,b.y*1.65));
    vec3 coat=ub.coating.rgb/max(ub.coating.a,.001);
    float bleed=.32+.34*ub.push+.18*(1.-ub.coating.a);
    col=mix(col,coat,ub.coating.a*(1.-bleed*bend));
    col=mix(col,vec3(.29,.50,.74),.10*accent*(1.-reflection));
    col=mix(col,vec3(1.),(.32+.62*reflection)*edge+.13*accent*reflection);
    // 光带从接触处掠过弧边，松开时随弹簧一起衰减。
    float flash=exp(-abs(length((uv-ub.contact)*ub.surface)-ub.push*ub.surface.x*.72)/18.);
    col+=ub.glow*(.08*pow(1.-uv.y,4.)+.10*bend*reflection)+.28*bend*ub.push*flash;
    col+=halo*(.045*ub.over+.15*ub.push);
    alpha*=ub.qt_Opacity;
    fragColor=vec4(clamp(col,0.,1.)*alpha,alpha);
}
