/* 使用透视相机的深度图做近场遮蔽和镜头景深。背景散焦不会改变实体的轮廓或位置。 */
(function(T){
  "use strict";
  if(!T)return;
  window.CubiniLens=class {
    constructor(gl){
      this.gl=gl;
      this.camera=new T.OrthographicCamera(-1,1,1,-1,0,1);
      this.scene=new T.Scene();
      this.uniforms={
        image:{value:null},depth:{value:null},clip:{value:new T.Vector2()},
        ortho:{value:0},pixel:{value:new T.Vector2()},focus:{value:4},mode:{value:0},
      };
      const shader=new T.ShaderMaterial({
        uniforms:this.uniforms,depthWrite:false,depthTest:false,
        vertexShader:`
          varying vec2 st;
          void main(){st=uv;gl_Position=vec4(position.xy,0.,1.);}`,
        fragmentShader:`
          uniform sampler2D image, depth;
          uniform vec2 clip, pixel;
          uniform float focus, mode, ortho;
          varying vec2 st;
          float distanceAt(vec2 p) {
            float d=texture2D(depth,p).r;
            if(ortho>0.)return mix(clip.x,clip.y,d);
            return clip.x*clip.y/(clip.y-d*(clip.y-clip.x));
          }
          void main(){
            float here=distanceAt(st);
            float blur=(1.-ortho)*smoothstep(.16,.85,abs(1.-focus/here));
            float radius=(mode==0.? .009 : mode==1.? .006:.0038)*blur;
            vec3 rgb=texture2D(image,st).rgb;
            vec2 basis=vec2(pixel.x/pixel.y,1.);
            vec2 ray=vec2(1.,0.);
            mat2 turn=mat2(-.73737,.67549,-.67549,-.73737);
            if(radius>.0004){
              float total=1.;
              for(int i=1;i<=16;i++){
                ray=turn*ray;
                vec2 uv=st+ray*basis*sqrt(float(i)/16.)*radius;
                float w=smoothstep(.64,.99,distanceAt(uv)/here);
                rgb+=texture2D(image,uv).rgb*w;
                total+=w;
              }
              rgb/=total;
            }
            // 相反成对的深度差抵消斜平面自身的遮蔽。
            float occlusion=0.;
            if(here<focus+4.){
              for(int j=0;j<8;j++){
                ray=turn*ray;
                float width=.015+.025*float(j);
                vec2 shift=ray*basis*width/here;
                float a=here-distanceAt(st+shift), b=here-distanceAt(st-shift);
                float m=width*1.85;
                occlusion+=max(0.,clamp(a/m,-1.,1.)*exp(-abs(a)*2.)+
                                   clamp(b/m,-1.,1.)*exp(-abs(b)*2.)-.04);
              }
            }
            float v=dot(st-.5,st-.5);
            rgb*=exp(-occlusion*.175)*(1.-v*.78);
            rgb*=mode==2.?vec3(1.08,.985,.91):vec3(.98,1.0,1.03);
            gl_FragColor=vec4(rgb,1.);
            #include <tonemapping_fragment>
            #include <colorspace_fragment>
          }`
      });
      this.scene.add(new T.Mesh(new T.PlaneGeometry(2,2),shader));
    }
    render(scene,cam,w,h,index,distance){
      const gl=this.gl;
      if(!this.target || this.target.width!==w || this.target.height!==h){
        this.target?.dispose();
        const half=gl.extensions.has("EXT_color_buffer_float");
        const rt=this.target=new T.WebGLRenderTarget(w,h,{
          type:half?T.HalfFloatType:T.UnsignedByteType,
          samples:Math.min(4,gl.capabilities.maxSamples),depthTexture:new T.DepthTexture(w,h),
        });
        this.uniforms.image.value=rt.texture;
        this.uniforms.depth.value=rt.depthTexture;
        this.uniforms.pixel.value.set(1/w,1/h);
      }
      this.uniforms.mode.value=index;
      this.uniforms.ortho.value=cam.isOrthographicCamera?1:0;
      this.uniforms.focus.value=distance;
      this.uniforms.clip.value.set(cam.near,cam.far);
      gl.setRenderTarget(this.target);
      gl.render(scene,cam);
      gl.setRenderTarget(null);
      gl.render(this.scene,this.camera);
    }
  };
})(window.THREE);
