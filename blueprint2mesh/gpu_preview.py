"""Hardware-accelerated OpenGL 3.3 (ModernGL, 4x MSAA) renderer matching blueprint2mesh.preview.render()."""
from __future__ import annotations
import numpy as np
import moderngl
from .gltf import MATERIALS, corners

VERT_SRC = """
#version 330
in vec3 in_pos;
in vec3 in_nrm;
in vec4 in_col;
in float in_rough;

uniform mat3 u_rot;
uniform vec3 u_center;
uniform float u_scale;
uniform vec2 u_viewport;

out vec3 v_nrm;
out vec4 v_col;
out float v_rough;

void main() {
    vec3 q = u_rot * (in_pos - u_center);
    float ndc_x = (q.x * u_scale) / (u_viewport.x * 0.5);
    float ndc_y = (q.y * u_scale) / (u_viewport.y * 0.5);
    float ndc_z = -q.z / 20000.0;
    gl_Position = vec4(ndc_x, ndc_y, ndc_z, 1.0);
    v_nrm = in_nrm;
    v_col = in_col;
    v_rough = in_rough;
}
"""

FRAG_SRC = """
#version 330
in vec3 v_nrm;
in vec4 v_col;
in float v_rough;

uniform vec3 u_light;
uniform vec3 u_halfv;
uniform vec3 u_view;

out vec4 f_color;

void main() {
    vec3 n = normalize(v_nrm);
    float ndotv = clamp(dot(n, u_view), 0.0, 1.0);
    float ndotl = clamp(dot(n, u_light), 0.0, 1.0);
    float ndoth = clamp(dot(n, u_halfv), 0.0, 1.0);
    float spec = (1.0 - v_rough) * 0.45 * pow(ndoth, 40.0);
    vec3 lin = v_col.rgb * (0.38 + 0.22 * ndotv + 0.85 * ndotl) + vec3(spec);
    vec3 srgb = pow(clamp(lin, 0.0, 1.0), vec3(1.0 / 2.2));
    f_color = vec4(srgb, v_col.a);
}
"""

_CTX = None
_PROG = None
_FBOS: dict[tuple[int, int], tuple] = {}


def _get_ctx():
    global _CTX, _PROG
    if _CTX is None:
        _CTX = moderngl.create_standalone_context()
        _PROG = _CTX.program(vertex_shader=VERT_SRC, fragment_shader=FRAG_SRC)
    return _CTX, _PROG


def _get_fbo(w: int, h: int):
    key = (w, h)
    if key not in _FBOS:
        ctx, _ = _get_ctx()
        msaa_col = ctx.renderbuffer((w, h), 4, samples=4)
        msaa_dep = ctx.depth_renderbuffer((w, h), samples=4)
        fbo_msaa = ctx.framebuffer(color_attachments=[msaa_col], depth_attachment=msaa_dep)
        res_col = ctx.texture((w, h), 4)
        fbo_res = ctx.framebuffer(color_attachments=[res_col])
        _FBOS[key] = (fbo_msaa, fbo_res)
    return _FBOS[key]


def pack_parts(parts, paint=None):
    """Pack parts into two contiguous float32 arrays (opaque, transparent) of [pos3, nrm3, col4, rough1]."""
    op_chunks = []
    tr_chunks = []
    all_v = []
    for p in parts:
        all_v.append(p.V)
        T, N, _ = corners(p)
        nf = len(T)
        if nf == 0:
            continue
        cols = np.empty((nf, 4), dtype=np.float32)
        roughs = np.empty((nf, 1), dtype=np.float32)
        is_trans = False
        m0 = p.mat[0]
        if all(m == m0 for m in p.mat):
            col, _me, ro, _e = MATERIALS[m0]
            if m0 == "paint" and paint is not None:
                col = paint
            al = col[3] if len(col) == 4 else 1.0
            cols[:] = (col[0], col[1], col[2], al)
            roughs[:] = ro
            is_trans = al < 0.999
        else:
            for i, m in enumerate(p.mat):
                col, _me, ro, _e = MATERIALS[m]
                if m == "paint" and paint is not None:
                    col = paint
                al = col[3] if len(col) == 4 else 1.0
                cols[i] = (col[0], col[1], col[2], al)
                roughs[i] = ro
                if al < 0.999:
                    is_trans = True
        pos3 = T.reshape(-1, 3).astype(np.float32)
        nrm3 = N.reshape(-1, 3).astype(np.float32)
        col3 = np.repeat(cols, 3, axis=0)
        rou3 = np.repeat(roughs, 3, axis=0)
        buf = np.hstack([pos3, nrm3, col3, rou3])
        if is_trans:
            tr_chunks.append(buf)
        else:
            op_chunks.append(buf)
    allv = np.vstack(all_v)
    op = np.vstack(op_chunks) if op_chunks else np.zeros((0, 11), np.float32)
    tr = np.vstack(tr_chunks) if tr_chunks else np.zeros((0, 11), np.float32)
    return op, tr, allv


def render(parts, az, el, w=900, h=520, scale=None, centre=None, ss=1, wire=False, bg=236, offsets=None, paint=None, packed=None):
    """GPU-rendered orthographic view matching blueprint2mesh.preview.render()."""
    from .preview import camera
    ctx, prog = _get_ctx()
    op, tr, allv = packed if packed is not None else pack_parts(parts, paint=paint)
    R = camera(az, el).astype(np.float32)
    c = ((allv.max(0) + allv.min(0)) / 2.0 if centre is None else np.asarray(centre, float)).astype(np.float32)
    if scale is None:
        q = (allv - c) @ R.T
        scale = float(0.92 * min(w / max(np.ptp(q[:, 0]), 1e-3), h / max(np.ptp(q[:, 1]), 1e-3)))
        c = (c + R[:2].T @ ((q.max(0) + q.min(0)) / 2.0)[:2]).astype(np.float32)

    L = (R.T @ (np.array([-0.45, 0.75, 0.6], np.float32) / np.linalg.norm([-0.45, 0.75, 0.6]))).astype(np.float32)
    hv = L + R[2]
    hv = (hv / np.linalg.norm(hv)).astype(np.float32)

    fbo_msaa, fbo_res = _get_fbo(w, h)
    fbo_msaa.use()
    bg_f = bg / 255.0
    ctx.clear(bg_f, bg_f, bg_f, 1.0, depth=1.0)
    ctx.enable(moderngl.DEPTH_TEST | moderngl.CULL_FACE)
    ctx.front_face = "ccw"
    ctx.cull_face = "back"
    ctx.disable(moderngl.BLEND)

    prog["u_rot"].write(R.T.astype(np.float32).tobytes())
    prog["u_center"].value = tuple(float(x) for x in c)
    prog["u_scale"].value = float(scale)
    prog["u_viewport"].value = (float(w), float(h))
    prog["u_light"].value = tuple(float(x) for x in L)
    prog["u_halfv"].value = tuple(float(x) for x in hv)
    prog["u_view"].value = tuple(float(x) for x in R[2])

    if len(op) > 0:
        vbo = ctx.buffer(op.tobytes())
        vao = ctx.vertex_array(prog, [(vbo, "3f 3f 4f 1f", "in_pos", "in_nrm", "in_col", "in_rough")])
        ctx.depth_mask = True
        vao.render(moderngl.TRIANGLES)
        vao.release()
        vbo.release()

    if len(tr) > 0:
        ctx.enable(moderngl.BLEND)
        ctx.blend_func = moderngl.SRC_ALPHA, moderngl.ONE_MINUS_SRC_ALPHA
        ctx.depth_mask = False
        vbo = ctx.buffer(tr.tobytes())
        vao = ctx.vertex_array(prog, [(vbo, "3f 3f 4f 1f", "in_pos", "in_nrm", "in_col", "in_rough")])
        vao.render(moderngl.TRIANGLES)
        vao.release()
        vbo.release()
        ctx.depth_mask = True
        ctx.disable(moderngl.BLEND)

    ctx.copy_framebuffer(fbo_res, fbo_msaa)
    raw = fbo_res.read(components=3)
    img = np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 3))
    return img[::-1, :, ::-1].copy()
