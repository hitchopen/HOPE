import { Mat4, Vec3, identity } from "./live3dMath";
import { MeshData, boxMesh } from "./live3dMesh";

// Small WebGL2 renderer for the live panel: one canvas, no third-party library.
export type Rgb = readonly [number, number, number];
export type DrawItem = { mesh: string; model: Mat4; color: Rgb; alpha: number };
export type LineItem = { points: readonly Vec3[]; color: Rgb; alpha: number; widthPx: number };
export type DotItem = { at: Vec3; color: Rgb; alpha: number; sizePx: number; style: "dot" | "ring" | "ball" };
export type ViewFrame = {
  /** Device pixels. */
  width: number;
  height: number;
  viewProjection: Mat4;
  eye: Vec3;
  table: Vec3;
  items: readonly DrawItem[];
  lines: readonly LineItem[];
  dots: readonly DotItem[];
};

const MESH_VS = `#version 300 es
uniform mat4 uVP; uniform mat4 uModel;
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNormal;
out vec3 vNormal; out vec3 vWorld;
void main(){ vec4 w=uModel*vec4(aPos,1.); vWorld=w.xyz; vNormal=mat3(uModel)*aNormal; gl_Position=uVP*w; }`;
const MESH_FS = `#version 300 es
precision highp float;
uniform vec3 uColor; uniform float uAlpha; uniform vec3 uEye; uniform float uGloss; uniform float uFlat;
in vec3 vNormal; in vec3 vWorld; out vec4 o;
void main(){
  vec3 n=normalize(vNormal); vec3 v=normalize(uEye-vWorld);
  if(dot(n,v)<0.) n=-n;
  vec3 key=normalize(vec3(-.35,-.55,1.05)), fill=normalize(vec3(-.8,.75,.35));
  float d=max(dot(n,key),0.), f=max(dot(n,fill),0.), sky=.5+.5*n.z;
  vec3 light=vec3(.17,.20,.26)+vec3(.15,.18,.24)*sky+vec3(.80,.79,.76)*d+vec3(.12,.17,.26)*f;
  vec3 c=uColor*light;
  float s=pow(max(dot(n,normalize(key+v)),0.),42.)*uGloss;
  float rim=pow(1.-max(dot(n,v),0.),3.)*.20;
  c+=vec3(s)+rim*vec3(.42,.60,.85);
  c=mix(c,uColor,uFlat); // Target and strike ghosts keep their colour in the shade.
  o=vec4(c*uAlpha,uAlpha);
}`;
const LINE_VS = `#version 300 es
uniform mat4 uVP; uniform vec2 uSize; uniform float uWidth;
layout(location=0) in vec2 aCorner; layout(location=1) in vec3 aA; layout(location=2) in vec3 aB;
out float vSide;
void main(){
  vec4 a=uVP*vec4(aA,1.), b=uVP*vec4(aB,1.);
  if(a.w<.01||b.w<.01){ gl_Position=vec4(2.,2.,2.,1.); return; }
  vec2 sa=a.xy/a.w*uSize*.5, sb=b.xy/b.w*uSize*.5, d=sb-sa; float l=length(d);
  d=l>1e-4?d/l:vec2(1.,0.); vec2 n=vec2(-d.y,d.x);
  float w=uWidth*.5+1.; vec4 c=aCorner.x<.5?a:b;
  vec2 off=n*aCorner.y*w+d*(aCorner.x<.5?-1.:1.)*uWidth*.3;
  vSide=aCorner.y*w; gl_Position=vec4(c.xy+off/(uSize*.5)*c.w,c.z-.0004*c.w,c.w);
}`;
const LINE_FS = `#version 300 es
precision highp float; uniform vec3 uColor; uniform float uAlpha; uniform float uWidth; in float vSide; out vec4 o;
void main(){ float a=uAlpha*clamp(uWidth*.5+.5-abs(vSide),0.,1.); if(a<.004)discard; o=vec4(uColor*a,a); }`;
const DOT_VS = `#version 300 es
uniform mat4 uVP; uniform vec2 uSize;
layout(location=0) in vec2 aCorner; layout(location=1) in vec3 aAt; layout(location=2) in vec4 aColor; layout(location=3) in vec2 aStyle;
out vec2 vUv; out vec4 vColor; flat out vec2 vStyle;
void main(){ vec4 c=uVP*vec4(aAt,1.); vUv=aCorner; vColor=aColor; vStyle=aStyle;
  gl_Position=c.w<.01?vec4(2.,2.,2.,1.):vec4(c.xy+aCorner*aStyle.x/uSize*c.w,c.z-.0012*c.w,c.w); }`;
const DOT_FS = `#version 300 es
precision highp float; in vec2 vUv; in vec4 vColor; flat in vec2 vStyle; out vec4 o;
void main(){
  float r=length(vUv), px=2./vStyle.x; vec3 c=vColor.rgb; float a;
  if(vStyle.y<.5) a=1.-smoothstep(1.-px*1.5,1.,r);
  else if(vStyle.y<1.5){ float ring=smoothstep(.62-px,.62,r)*(1.-smoothstep(1.-px*1.5,1.,r)); float core=1.-smoothstep(.26,.26+px*1.5,r);
    float disc=1.-smoothstep(1.-px*1.5,1.,r); c=mix(vec3(.03,.06,.10),c,max(ring,core)); a=disc*max(max(ring,core),.72); }
  else { float body=1.-smoothstep(.60-px,.60,r); vec2 h=vUv-vec2(-.18,.20);
    c=mix(c*.62,c,smoothstep(.75,.05,length(h))); c=mix(c,vec3(1.,.97,.88),smoothstep(.30,.0,length(h))*.85);
    float glow=(1.-smoothstep(.55,1.,r))*.38; a=max(body,glow); if(body<.5) c=vColor.rgb; }
  a*=vColor.a; if(a<.004)discard; o=vec4(c*a,a);
}`;
const PLANE_VS = `#version 300 es
uniform mat4 uVP; layout(location=0) in vec3 aPos; layout(location=1) in vec2 aUv; out vec2 vUv; out vec3 vWorld;
void main(){ vUv=aUv; vWorld=aPos; gl_Position=uVP*vec4(aPos,1.); }`;
const GRID_FS = `#version 300 es
precision highp float; in vec2 vUv; in vec3 vWorld; uniform vec3 uColor; uniform vec2 uCell; uniform float uAlpha; uniform float uFade; uniform vec2 uCenter; out vec4 o;
void main(){
  vec2 g=vUv/uCell, w=fwidth(g); vec2 l=1.-smoothstep(vec2(0.),w*1.25,abs(fract(g-.5)-.5));
  vec2 fine=1.-smoothstep(vec2(.25),vec2(.6),w); // Melt into an even tone instead of shimmering far away.
  float a=max(l.x*fine.x,l.y*fine.y)+.18*(1.-min(fine.x,fine.y));
  if(uFade>0.) a*=1.-smoothstep(uFade*.35,uFade,distance(vWorld.xy,uCenter));
  a*=uAlpha; if(a<.004)discard; o=vec4(uColor*a,a);
}`;
const BACK_VS = `#version 300 es
layout(location=0) in vec2 aCorner; out float vY; void main(){ vY=aCorner.y*.5+.5; gl_Position=vec4(aCorner,1.,1.); }`;
const BACK_FS = `#version 300 es
precision highp float; in float vY; uniform vec3 uTop; uniform vec3 uBottom; out vec4 o; void main(){ o=vec4(mix(uBottom,uTop,vY),1.); }`;

const FLOOR_Z = -0.76;
const TABLE = { length: 2.74, width: 1.525, net: 0.1525, post: 1.83 };
const BLUE: Rgb = [0.115, 0.315, 0.60];
const WHITE: Rgb = [0.86, 0.93, 1.0];
const STEEL: Rgb = [0.20, 0.27, 0.36];

type Program = { program: WebGLProgram; uniform: (name: string) => WebGLUniformLocation | null };
type GpuMesh = { vao: WebGLVertexArrayObject; count: number; triangles: number };

export class LiveRenderer {
  private readonly meshes = new Map<string, GpuMesh>();
  private readonly mesh: Program;
  private readonly line: Program;
  private readonly dot: Program;
  private readonly grid: Program;
  private readonly back: Program;
  private readonly quad: WebGLBuffer;
  private readonly backVao: WebGLVertexArrayObject;
  private readonly lineVao: WebGLVertexArrayObject;
  private readonly lineData: WebGLBuffer;
  private readonly dotVao: WebGLVertexArrayObject;
  private readonly dotData: WebGLBuffer;
  private readonly floorVao: WebGLVertexArrayObject;
  private readonly netVao: WebGLVertexArrayObject;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.mesh = this.build(MESH_VS, MESH_FS);
    this.line = this.build(LINE_VS, LINE_FS);
    this.dot = this.build(DOT_VS, DOT_FS);
    this.grid = this.build(PLANE_VS, GRID_FS);
    this.back = this.build(BACK_VS, BACK_FS);
    this.quad = this.buffer(new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]));
    this.backVao = this.vao(() => { this.attribute(this.quad, 0, 2, 8, 0); });
    this.lineData = this.buffer(new Float32Array(0));
    this.lineVao = this.vao(() => {
      this.attribute(this.buffer(new Float32Array([0, -1, 0, 1, 1, -1, 1, 1])), 0, 2, 8, 0);
      this.attribute(this.lineData, 1, 3, 24, 0, 1);
      this.attribute(this.lineData, 2, 3, 24, 12, 1);
    });
    this.dotData = this.buffer(new Float32Array(0));
    this.dotVao = this.vao(() => {
      this.attribute(this.quad, 0, 2, 8, 0);
      this.attribute(this.dotData, 1, 3, 36, 0, 1);
      this.attribute(this.dotData, 2, 4, 36, 12, 1);
      this.attribute(this.dotData, 3, 2, 36, 28, 1);
    });
    this.floorVao = this.plane([[-9, -9, 0], [9, -9, 0], [-9, 9, 0], [9, 9, 0]], [[-9, -9], [9, -9], [-9, 9], [9, 9]]);
    const half = TABLE.post / 2;
    this.netVao = this.plane([[0, -half, 0], [0, half, 0], [0, -half, TABLE.net], [0, half, TABLE.net]],
      [[0, 0], [TABLE.post, 0], [0, TABLE.net], [TABLE.post, TABLE.net]]);
    this.tableMeshes();
  }

  has(name: string): boolean { return this.meshes.has(name); }
  get triangles(): number { return [...this.meshes.values()].reduce((sum, m) => sum + m.triangles, 0); }

  upload(name: string, data: MeshData): void {
    const positions = this.buffer(data.positions);
    const normals = this.buffer(data.normals);
    this.meshes.set(name, {
      vao: this.vao(() => { this.attribute(positions, 0, 3, 12, 0); this.attribute(normals, 1, 3, 12, 0); }),
      count: data.positions.length / 3, triangles: data.triangles,
    });
  }

  render(view: ViewFrame): void {
    const { gl } = this;
    gl.viewport(0, 0, view.width, view.height);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthFunc(gl.LEQUAL);
    this.background();
    this.floor(view);
    this.solids(view, false);
    this.net(view);
    this.solids(view, true);
    this.drawLines(view);
    this.drawDots(view);
  }

  dispose(): void { this.gl.getExtension("WEBGL_lose_context")?.loseContext(); }

  private background(): void {
    const { gl } = this;
    gl.disable(gl.DEPTH_TEST);
    gl.useProgram(this.back.program);
    gl.uniform3f(this.back.uniform("uTop"), 0.048, 0.074, 0.112);
    gl.uniform3f(this.back.uniform("uBottom"), 0.066, 0.104, 0.155);
    gl.bindVertexArray(this.backVao);
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    gl.enable(gl.DEPTH_TEST);
  }

  private floor(view: ViewFrame): void {
    const { gl, grid } = this;
    gl.useProgram(grid.program);
    gl.uniformMatrix4fv(grid.uniform("uVP"), false, this.shifted(view.viewProjection, [view.table[0], view.table[1], view.table[2] + FLOOR_Z]));
    gl.uniform3f(grid.uniform("uColor"), 0.36, 0.50, 0.68);
    gl.uniform2f(grid.uniform("uCell"), 0.5, 0.5);
    gl.uniform1f(grid.uniform("uAlpha"), 0.34);
    gl.uniform1f(grid.uniform("uFade"), 7.5);
    gl.uniform2f(grid.uniform("uCenter"), 0, 0);
    gl.depthMask(false);
    gl.bindVertexArray(this.floorVao);
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    gl.depthMask(true);
  }

  private net(view: ViewFrame): void {
    const { gl, grid } = this;
    gl.useProgram(grid.program);
    gl.uniformMatrix4fv(grid.uniform("uVP"), false, this.shifted(view.viewProjection, view.table));
    gl.uniform3f(grid.uniform("uColor"), 0.62, 0.74, 0.88);
    gl.uniform2f(grid.uniform("uCell"), 0.022, 0.022);
    gl.uniform1f(grid.uniform("uAlpha"), 0.62);
    gl.uniform1f(grid.uniform("uFade"), 0);
    gl.depthMask(false);
    gl.bindVertexArray(this.netVao);
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    gl.depthMask(true);
  }

  private solids(view: ViewFrame, transparent: boolean): void {
    const { gl, mesh } = this;
    gl.useProgram(mesh.program);
    gl.uniformMatrix4fv(mesh.uniform("uVP"), false, view.viewProjection);
    gl.uniform3f(mesh.uniform("uEye"), view.eye[0], view.eye[1], view.eye[2]);
    gl.uniform1f(mesh.uniform("uFlat"), transparent ? 0.55 : 0);
    const draw = (name: string, model: Mat4, color: Rgb, alpha: number, gloss: number) => {
      const found = this.meshes.get(name);
      if (found == undefined) { return; }
      gl.uniformMatrix4fv(mesh.uniform("uModel"), false, model);
      gl.uniform3f(mesh.uniform("uColor"), color[0], color[1], color[2]);
      gl.uniform1f(mesh.uniform("uAlpha"), alpha);
      gl.uniform1f(mesh.uniform("uGloss"), gloss);
      gl.bindVertexArray(found.vao);
      gl.drawArrays(gl.TRIANGLES, 0, found.count);
    };
    if (!transparent) {
      const at = identity();
      at.set([view.table[0], view.table[1], view.table[2]], 12);
      draw("table:top", at, BLUE, 1, 0.10);
      draw("table:lines", at, WHITE, 1, 0);
      draw("table:steel", at, STEEL, 1, 0.12);
      draw("table:tape", at, WHITE, 1, 0);
    }
    gl.depthMask(!transparent);
    for (const item of view.items) {
      if (item.alpha < 1 === transparent) { draw(item.mesh, item.model, item.color, item.alpha, 0.16); }
    }
    gl.depthMask(true);
  }

  private drawLines(view: ViewFrame): void {
    const { gl, line } = this;
    gl.useProgram(line.program);
    gl.uniformMatrix4fv(line.uniform("uVP"), false, view.viewProjection);
    gl.uniform2f(line.uniform("uSize"), view.width, view.height);
    gl.bindVertexArray(this.lineVao);
    gl.depthMask(false);
    for (const item of view.lines) {
      const n = item.points.length - 1;
      if (n < 1) { continue; }
      const data = new Float32Array(n * 6);
      for (let i = 0; i < n; i++) { data.set(item.points[i]!, i * 6); data.set(item.points[i + 1]!, i * 6 + 3); }
      gl.bindBuffer(gl.ARRAY_BUFFER, this.lineData);
      gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
      gl.uniform3f(line.uniform("uColor"), item.color[0], item.color[1], item.color[2]);
      gl.uniform1f(line.uniform("uAlpha"), item.alpha);
      gl.uniform1f(line.uniform("uWidth"), item.widthPx);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, n);
    }
    gl.depthMask(true);
  }

  private drawDots(view: ViewFrame): void {
    if (view.dots.length === 0) { return; }
    const { gl, dot } = this;
    const data = new Float32Array(view.dots.length * 9);
    view.dots.forEach((d, i) => {
      data.set([...d.at, ...d.color, d.alpha, d.sizePx, d.style === "dot" ? 0 : d.style === "ring" ? 1 : 2], i * 9);
    });
    gl.useProgram(dot.program);
    gl.uniformMatrix4fv(dot.uniform("uVP"), false, view.viewProjection);
    gl.uniform2f(dot.uniform("uSize"), view.width, view.height);
    gl.bindVertexArray(this.dotVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.dotData);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    gl.depthMask(false);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, view.dots.length);
    gl.depthMask(true);
  }

  private tableMeshes(): void {
    const { length, width } = TABLE;
    const boxes = (name: string, list: readonly (readonly [readonly number[], readonly number[]])[]) => {
      const parts = list.map(([center, size]) => boxMesh(center, size));
      const positions = new Float32Array(parts.flatMap((p) => p.positions));
      this.upload(name, { positions, normals: new Float32Array(parts.flatMap((p) => p.normals)), triangles: positions.length / 9 });
    };
    boxes("table:top", [[[0, 0, -0.013], [length, width, 0.026]]]);
    const z = 0.0006, edge = 0.02;
    boxes("table:lines", [
      [[0, width / 2 - edge / 2, z], [length, edge, 0.0012]], [[0, -width / 2 + edge / 2, z], [length, edge, 0.0012]],
      [[length / 2 - edge / 2, 0, z], [edge, width, 0.0012]], [[-length / 2 + edge / 2, 0, z], [edge, width, 0.0012]],
      [[0, 0, z], [length, 0.005, 0.0012]],
    ]);
    const steel: (readonly [readonly number[], readonly number[]])[] = [[[0, 0, -0.05], [length - 0.10, width - 0.10, 0.048]]];
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) { steel.push([[sx * 1.02, sy * 0.60, -0.415], [0.05, 0.05, 0.69]]); }
      steel.push([[sx * 1.02, 0, -0.58], [0.035, 1.2, 0.035]]);
    }
    for (const sy of [-1, 1]) {
      steel.push([[0, (sy * TABLE.post) / 2, 0.075], [0.022, 0.022, 0.175]], [[0, sy * 0.84, -0.03], [0.07, 0.17, 0.035]]);
    }
    boxes("table:steel", steel);
    boxes("table:tape", [[[0, 0, TABLE.net - 0.006], [0.006, TABLE.post, 0.013]]]);
  }

  private shifted(viewProjection: Mat4, by: Vec3): Mat4 {
    const m = new Float32Array(viewProjection);
    for (let r = 0; r < 4; r++) { m[12 + r] = viewProjection[r]! * by[0] + viewProjection[4 + r]! * by[1] + viewProjection[8 + r]! * by[2] + viewProjection[12 + r]!; }
    return m;
  }

  private plane(corners: readonly Vec3[], uvs: readonly (readonly [number, number])[]): WebGLVertexArrayObject {
    const data = this.buffer(new Float32Array(corners.flatMap((c, i) => [...c, ...uvs[i]!])));
    return this.vao(() => { this.attribute(data, 0, 3, 20, 0); this.attribute(data, 1, 2, 20, 12); });
  }

  private buffer(data: Float32Array): WebGLBuffer {
    const { gl } = this;
    const buffer = gl.createBuffer();
    if (buffer == undefined) { throw new Error("webgl_buffer"); }
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    return buffer;
  }

  private vao(setup: () => void): WebGLVertexArrayObject {
    const vao = this.gl.createVertexArray();
    if (vao == undefined) { throw new Error("webgl_vertex_array"); }
    this.gl.bindVertexArray(vao);
    setup();
    this.gl.bindVertexArray(null);
    return vao;
  }

  private attribute(buffer: WebGLBuffer, index: number, size: number, stride: number, offset: number, divisor = 0): void {
    const { gl } = this;
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.enableVertexAttribArray(index);
    gl.vertexAttribPointer(index, size, gl.FLOAT, false, stride, offset);
    gl.vertexAttribDivisor(index, divisor);
  }

  private build(vertex: string, fragment: string): Program {
    const { gl } = this;
    const program = gl.createProgram();
    if (program == undefined) { throw new Error("webgl_program"); }
    for (const [type, source] of [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, fragment]] as const) {
      const shader = gl.createShader(type);
      if (shader == undefined) { throw new Error("webgl_shader"); }
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      if (gl.getShaderParameter(shader, gl.COMPILE_STATUS) !== true) { throw new Error(gl.getShaderInfoLog(shader) ?? "shader"); }
      gl.attachShader(program, shader);
    }
    gl.linkProgram(program);
    if (gl.getProgramParameter(program, gl.LINK_STATUS) !== true) { throw new Error(gl.getProgramInfoLog(program) ?? "program"); }
    const cache = new Map<string, WebGLUniformLocation | null>();
    return { program, uniform: (name) => {
      if (!cache.has(name)) { cache.set(name, gl.getUniformLocation(program, name)); }
      return cache.get(name) ?? null;
    } };
  }
}
