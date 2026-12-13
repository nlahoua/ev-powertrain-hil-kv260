// SPDX-License-Identifier: MIT
#ifndef SHADERS_H
#define SHADERS_H

#include <GLES2/gl2.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct {
    float px, py, pz;
    float nx, ny, nz;
    float u, v;
    float r, g, b, a;
} Vertex; /* 48 bytes */

/* defs: optional "#define ...\n" lines put in front of src (variants) */
static inline GLuint shader_compile_defs(GLenum type, const char *defs, const char *src, const char *label) {
    GLuint sh = glCreateShader(type);
    if (!sh) {
        fprintf(stderr, "shader_compile(%s): glCreateShader failed\n", label ? label : "unknown");
        return 0;
    }
    const char *parts[2] = { defs ? defs : "", src };
    glShaderSource(sh, 2, parts, NULL);
    glCompileShader(sh);
    GLint ok = GL_FALSE;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint log_len = 0;
        glGetShaderiv(sh, GL_INFO_LOG_LENGTH, &log_len);
        char *log_buf = (char *)malloc((size_t)(log_len > 1 ? log_len : 256));
        if (log_buf) {
            glGetShaderInfoLog(sh, log_len > 1 ? log_len : 256, NULL, log_buf);
            fprintf(stderr, "Shader compile error [%s %s]:\n%s\n", label ? label : "unknown",
                    type == GL_VERTEX_SHADER ? "VS" : "FS", log_buf);
            free(log_buf);
        }
        {
            /* numbered source, so errors reported by the board driver can be located */
            int line = 1;
            const char *p = src;
            fprintf(stderr, "%4d: ", line);
            while (*p) {
                fputc(*p, stderr);
                if (*p == '\n' && p[1]) fprintf(stderr, "%4d: ", ++line);
                ++p;
            }
            fputc('\n', stderr);
        }
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

static inline GLuint shader_compile(GLenum type, const char *src, const char *label) {
    return shader_compile_defs(type, NULL, src, label);
}

/* fs_defs: optional defines for the fragment shader only */
static inline GLuint shader_build_program_defs(const char *vs_src, const char *fs_src,
                                               const char *fs_defs, const char *name) {
    GLuint vs = shader_compile(GL_VERTEX_SHADER, vs_src, name);
    if (!vs) return 0;
    GLuint fs = shader_compile_defs(GL_FRAGMENT_SHADER, fs_defs, fs_src, name);
    if (!fs) {
        glDeleteShader(vs);
        return 0;
    }
    GLuint prog = glCreateProgram();
    if (!prog) {
        glDeleteShader(vs);
        glDeleteShader(fs);
        return 0;
    }
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);

    glBindAttribLocation(prog, 0, "aPos");
    glBindAttribLocation(prog, 1, "aNormal");
    glBindAttribLocation(prog, 2, "aUV");
    glBindAttribLocation(prog, 3, "aColor");

    glLinkProgram(prog);
    GLint ok = GL_FALSE;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint log_len = 0;
        glGetProgramiv(prog, GL_INFO_LOG_LENGTH, &log_len);
        char *log_buf = (char *)malloc((size_t)(log_len > 1 ? log_len : 256));
        if (log_buf) {
            glGetProgramInfoLog(prog, log_len > 1 ? log_len : 256, NULL, log_buf);
            fprintf(stderr, "Program link error [%s]:\n%s\n", name ? name : "unknown", log_buf);
            free(log_buf);
        }
        glDeleteShader(vs);
        glDeleteShader(fs);
        glDeleteProgram(prog);
        return 0;
    }
    glDeleteShader(vs);
    glDeleteShader(fs);
    return prog;
}

static inline GLuint shader_build_program(const char *vs_src, const char *fs_src, const char *name) {
    return shader_build_program_defs(vs_src, fs_src, NULL, name);
}

#ifdef SHADERS_INCLUDE_SOURCES

/*
 * Conventions (Mali-400 MP friendly):
 *  - Vertex shaders run in highp, fragment shaders in mediump (FP16). Work
 *    that does not need per-pixel frequency (fog, sky ambient, Fresnel on
 *    large flat surfaces, shadow-map coordinates) lives in the vertex shader.
 *  - Uniforms shared by both stages carry an explicit "mediump" in both.
 *  - Lighting is linear HDR, the mood exposure is pre-multiplied into every
 *    light colour on the CPU. Every scene shader ends in finalColor(): a
 *    rational tonemapper whose coefficients are uniforms - filmic
 *    Hejl-Burgess-Dawson (gamma included) for the screen, Reinhard for the
 *    reflection probes, so probe texels decode back to HDR with decodeEnv().
 *  - Output alpha is the bloom mask consumed by the post-processing chain.
 *  - Sharp specular lobes use |R - L|^2 instead of dot(R, L) to stay precise
 *    in FP16.
 */

#define GLSL_VS_HEAD \
    "precision highp float;\n" \
    "attribute vec3 aPos;\n" \
    "attribute vec3 aNormal;\n" \
    "attribute vec2 aUV;\n" \
    "attribute vec4 aColor;\n" \
    "uniform mat4 uVP;\n" \
    "uniform vec3 uCamPos;\n" \
    "uniform mediump vec3 uSunDir;\n" \
    "uniform vec3 uSH[4];\n" \
    "uniform vec4 uUpLight;\n" \
    "uniform vec3 uFogCol;\n" \
    "uniform vec3 uSunHaze;\n" \
    "uniform vec4 uFogP;\n" \
    "uniform vec4 uShXf;\n" \
    "uniform vec2 uSunK;\n" \
    "vec2 shadowUV(vec3 p) { return (p.xz - uSunK * p.y - uShXf.xy) * uShXf.zw; }\n" \
    "vec3 skyAmb(vec3 n) { return max(uSH[0] + uSH[1] * n.x + uSH[2] * n.y + uSH[3] * n.z, vec3(0.0)); }\n" \
    "vec3 ambient(vec3 n, float y) {\n" \
    "    return skyAmb(n) + uUpLight.rgb * (exp2(-max(y, 0.0) * uUpLight.w) * (0.6 - 0.4 * n.y));\n" \
    "}\n" \
    "vec4 fogTerm(vec3 p, out vec3 V) {\n" \
    "    vec3 d = p - uCamPos;\n" \
    "    float dist = length(d);\n" \
    "    V = -d / max(dist, 0.001);\n" \
    "    float dh = p.y - uCamPos.y;\n" \
    "    float e0 = exp(-uFogP.y * max(uCamPos.y, 0.0));\n" \
    "    float e1 = exp(-uFogP.y * max(p.y, 0.0));\n" \
    "    float hfac = abs(dh) > 0.05 ? (e0 - e1) / (uFogP.y * dh) : e0;\n" \
    "    float amt = min(1.0 - exp(-uFogP.x * dist * hfac), uFogP.z);\n" \
    "    amt = max(amt, smoothstep(800.0, 1150.0, dist));\n" \
    "    float s = max(dot(-V, uSunDir), 0.0);\n" \
    "    float s2 = s * s;\n" \
    "    float s4 = s2 * s2;\n" \
    "    float s8 = s4 * s4;\n" \
    "    return vec4(uFogCol + uSunHaze * (s8 * s8 * 0.55 + s4 * 0.30 + s * 0.15), amt);\n" \
    "}\n"

#define GLSL_FS_HEAD \
    "precision mediump float;\n" \
    "uniform mediump vec3 uSunDir;\n" \
    "uniform mediump vec3 uSunCol;\n" \
    "uniform vec4 uTM;\n" \
    "uniform vec3 uTME;\n" \
    "vec3 tonemap(vec3 c) {\n" \
    "    vec3 x = clamp(c, 0.0, 60.0);\n" \
    "    return (x * (uTM.x * x + uTM.y)) / (x * (uTM.z * x + uTM.w) + uTME.x);\n" \
    "}\n" \
    "vec4 finalColor(vec3 c) {\n" \
    "    float l = dot(c, vec3(0.30, 0.59, 0.11));\n" \
    "    return vec4(tonemap(c), clamp(l * uTME.y + uTME.z, 0.0, 1.0));\n" \
    "}\n" \
    "vec3 decodeEnv(vec3 d) { return d / max(vec3(1.0) - d, vec3(0.04)); }\n" \
    "float lobe(vec3 R, vec3 L, float sharp) { vec3 d = R - L; return exp2(-dot(d, d) * sharp); }\n"

#define GLSL_FS_SHADOW \
    "uniform sampler2D uShadow;\n" \
    "uniform vec4 uShP;\n" \
    "float visElev(vec4 sm, float h) {\n" \
    "    float H = sm.r * sm.r * uShP.x;\n" \
    "    return clamp((h - H) / (0.4 + sm.r * uShP.y) + 1.0, 0.0, 1.0);\n" \
    "}\n"

/* ------------------------------------------------------------------ */
/* Sky dome: per-vertex single-scattering radiance, clouds, sun glow   */
/* ------------------------------------------------------------------ */
static const char *SKY_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "attribute vec4 aColor;\n"
    "uniform mat4 uMVP;\n"
    "uniform vec2 uCloudScroll;\n"
    "varying vec3 vDir;\n"
    "varying vec3 vSky;\n"
    "varying vec3 vCl;\n"
    "void main() {\n"
    "    vDir = aPos;\n"
    "    vSky = aColor.rgb;\n"
    /* cloud-plane projection and horizon fade per vertex: the dome rings are
       dense enough to keep the error near 1 %, and the cloud fetch is then
       not a dependent read */
    "    float h = max(aPos.y, 0.0);\n"
    "    vCl = vec3(aPos.xz * (0.24 / (h + 0.085)) + uCloudScroll, smoothstep(0.0, 0.10, h));\n"
    "    vec4 p = uMVP * vec4(aPos, 1.0);\n"
    "    gl_Position = p.xyww;\n"
    "}\n";

static const char *SKY_FS =
    GLSL_FS_HEAD
    "uniform vec3 uSunGlow;\n"
    "uniform vec3 uCloudLit;\n"
    "uniform vec3 uCloudShade;\n"
    "uniform vec3 uStarCol;\n"
    "uniform vec4 uCloudP;\n"
    "uniform sampler2D uCloudTex;\n"
    "varying vec3 vDir;\n"
    "varying vec3 vSky;\n"
    "varying vec3 vCl;\n"
    "void main() {\n"
    "#ifdef NOSUN\n"
    "    vec3 col = vSky;\n"
    "#else\n"
    /* the interpolated dome direction stays within 0.3 % of unit length */
    "    vec3 d = (vDir - uSunDir) * 24.0;\n"
    "    float r2 = dot(d, d);\n"
    "    vec3 col = vSky + uSunGlow * (0.05 / (r2 + 0.05) + 0.40 / (r2 + 2.5));\n"
    "#endif\n"
    "    vec4 cl = texture2D(uCloudTex, vCl.xy);\n"
    "    float hf = vCl.z;\n"
    "    float dens = clamp(cl.r * uCloudP.x, 0.0, 1.0) * hf;\n"
    "    float lit = 1.0 - cl.g * 0.8;\n"
    "    vec3 cc = mix(uCloudShade, uCloudLit, lit);\n"
    "#ifndef NOSUN\n"
    "    cc += uSunGlow * (uCloudP.z * (1.0 - cl.r * 0.55) / (1.0 + r2 * 0.12));\n"
    "#endif\n"
    /* (no mood has stars: uStarCol * cl.a is left out) */
    "    col = mix(col, cc * 0.85 + col * 0.15, cl.b * hf * uCloudP.w);\n"
    "    col = mix(col, cc, dens);\n"
    "    gl_FragColor = finalColor(col);\n"
    "}\n";

/*
 * Sky of the reflection-probe faces: a 36-vertex box that copies the sky
 * cube (same face size, same Reinhard encoding) instead of the 4896-vertex
 * dome with the full sky shader.
 */
static const char *SKYBOX_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "uniform mat4 uMVP;\n"
    "varying vec3 vDir;\n"
    "void main() {\n"
    "    vDir = aPos;\n"
    "    vec4 p = uMVP * vec4(aPos, 1.0);\n"
    "    gl_Position = p.xyww;\n"
    "}\n";

static const char *SKYBOX_FS =
    "precision mediump float;\n"
    "uniform samplerCube uEnv;\n"
    "varying vec3 vDir;\n"
    "void main() {\n"
    "    gl_FragColor = textureCube(uEnv, vDir);\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Asphalt: wet/dry PBR-ish, probe reflections, baked shadows & lamps   */
/* ------------------------------------------------------------------ */
static const char *ROAD_VS =
    GLSL_VS_HEAD
    "uniform vec3 uCarPos;\n"
    "uniform vec2 uCarFwd;\n"
    "uniform vec3 uPrbPos;\n"
    "varying vec2 vUV;\n"
    "varying vec2 vShUV;\n"
    "varying vec3 vV;\n"
    "varying vec4 vFog;\n"
    "varying vec2 vLight;\n"
    "varying vec3 vAmb;\n"
    "varying vec3 vPrb;\n"
    "void main() {\n"
    "    vec3 V;\n"
    "    vFog = fogTerm(aPos, V);\n"
    "    vV = V;\n"
    /* relative to the probe in highp here: small enough for mediump later */
    "    vPrb = aPos - uPrbPos;\n"
    "    vShUV = shadowUV(aPos);\n"
    "    vAmb = ambient(vec3(0.0, 1.0, 0.0), aPos.y);\n"
    /* position relative to the player's car -> car light texture (head pool,
       tail glow over 40 x 80 m); affine, so exact per vertex */
    "    vec2 d = aPos.xz - uCarPos.xz;\n"
    "    vLight = vec2(dot(d, vec2(-uCarFwd.y, uCarFwd.x)) * (1.0 / 40.0) + 0.5,\n"
    "                  (dot(d, uCarFwd) + 16.0) * (1.0 / 80.0));\n"
    "    vUV = aUV;\n"
    "    gl_Position = uVP * vec4(aPos, 1.0);\n"
    "}\n";

/*
 * The most expensive surface on screen (Mali-400 runs it on a third of the
 * pixels), so normalisations of the near-vertical bump normals are series
 * expansions, the car lights come from a texture, and only the wet variant
 * (compiled with WET) takes the box projection and the three streak taps.
 * The Mali-400 compiler schedules close to source order: computing values
 * long before their use (e.g. the lighting ahead of the env fetch) costs
 * registers and measurably more time, so keep this order.
 */
static const char *ROAD_FS =
    GLSL_FS_HEAD
    GLSL_FS_SHADOW
    "uniform sampler2D uTex;\n"
    "uniform sampler2D uNorm;\n"
    "uniform sampler2D uLightTex;\n"
    "uniform samplerCube uEnv;\n"
    "uniform vec3 uLampCol;\n"
    "uniform vec3 uHeadCol;\n"
    "uniform vec3 uTailCol;\n"
    "uniform vec4 uRoadP;\n"
    "uniform vec3 uPrbMin;\n"
    "uniform vec3 uPrbMax;\n"
    "varying vec2 vUV;\n"
    "varying vec2 vShUV;\n"
    "varying vec3 vV;\n"
    "varying vec4 vFog;\n"
    "varying vec2 vLight;\n"
    "varying vec3 vAmb;\n"
    "varying vec3 vPrb;\n"
    "void main() {\n"
    "    vec4 t = texture2D(uTex, vUV);\n"
    "    vec4 nr = texture2D(uNorm, vUV);\n"
    "    vec4 sm = texture2D(uShadow, vShUV);\n"
    "#ifdef CARLIGHT\n"
    "    vec2 cl = texture2D(uLightTex, vLight).rg;\n"
    "#endif\n"
    "    float wet = clamp(t.a * uRoadP.x + uRoadP.y, 0.0, 1.0);\n"
    "    vec3 alb = t.rgb * t.rgb * (1.0 - 0.45 * wet);\n"
    "    vec2 nd = nr.rg * 2.0 - 1.0;\n"
    "#ifndef WET\n"
    /* N.L of the bump normal (nxy, 1) / |(nxy, 1)|, inverse length as series */
    "    vec2 nxy = nd * (1.0 - 0.8 * wet);\n"
    "    float sn = dot(nxy, nxy);\n"
    "    float ndl = max((dot(nxy, uSunDir.xz) + uSunDir.y) * (1.0 - sn * (0.5 - 0.375 * sn)), 0.0);\n"
    "#endif\n"
    /* the reflection lobe of rough asphalt is far wider than the env blur:
       reflect off a smoothed normal (nrx, 1) faded at grazing view angles, or
       grazing specular breaks into tiles; |nrx| < 0.3 keeps the series exact */
    "    vec3 V = normalize(vV);\n"
    "    vec2 nrx = nd * ((0.3 - 0.3 * wet) * min(V.y * 5.0, 1.0));\n"
    "    float sr = dot(nrx, nrx);\n"
    "    float vn = V.y + dot(V.xz, nrx);\n"
    "    float f1 = 1.0 - max(vn * (1.0 - 0.5 * sr), 0.0);\n"
    "    float f2 = f1 * f1;\n"
    "    float fres = 0.04 + 0.96 * f2 * f2 * f1;\n"
    "    vec3 R = vec3(nrx.x, 1.0, nrx.y) * (2.0 * vn * (1.0 - sr)) - V;\n"
    "    R.y = abs(R.y);\n"
    /* a rain film is not a mirror: keep some blur, damped at grazing angles */
    "    float rough = mix(nr.b, 0.34, wet);\n"
    "    float lod = (rough * 4.0 + 0.8 * wet) * min(V.y * 4.0 + 0.35, 1.0);\n"
    "#ifdef WET\n"
    /* parallax correction: the probe saw the street from the car, so follow
       the reflected ray to the street box (facades) and look that point up.
       Offsetting R away from zero keeps the reciprocals finite in fp16; the
       axis R points along most bounds t, so the hit stays finite as well.
       The cube lookup projects onto the major axis itself, so the hit point
       (|Rh| < 1000) is used as the direction without normalising. Dry
       asphalt reflects through mip 2..4, where the parallax is lost in the
       blur, so only the wet variant pays for it */
    "    vec3 iR = 1.0 / (R + (step(0.0, R) * 2.0 - 1.0) * 0.02);\n"
    "    vec3 P = clamp(vPrb, uPrbMin, uPrbMax);\n"
    "    vec3 tF = max((uPrbMax - P) * iR, (uPrbMin - P) * iR);\n"
    "    vec3 Rh = P + R * min(min(tF.x, tF.y), tF.z);\n"
    /* wet asphalt smears reflections towards the viewer: three taps spread
       in elevation (vertical streaks on screen), blurred sideways by the mip */
    "    vec3 Ra = abs(Rh);\n"
    "    vec3 sv = vec3(0.0, (0.025 + 0.085 * wet) * max(max(Ra.x, Ra.y), Ra.z), 0.0);\n"
    "    vec3 e = textureCube(uEnv, Rh, lod).rgb * 2.0\n"
    "           + textureCube(uEnv, Rh + sv, lod).rgb\n"
    "           + textureCube(uEnv, Rh - sv, lod).rgb;\n"
    "    vec3 env = decodeEnv(e * 0.25) * uRoadP.w;\n"
    "#else\n"
    "    vec3 env = decodeEnv(textureCube(uEnv, R, lod).rgb) * uRoadP.w;\n"
    "#endif\n"
    "    float ao = sm.b * nr.a;\n"
    "#ifdef WET\n"
    /* rain only falls in the overcast night mood: next to the street lamps
       the moon adds nothing, so the direct-sun terms are left out */
    "#ifdef CARLIGHT\n"
    "    vec3 diff = alb * (vAmb * ao + uLampCol * (sm.a * sm.a) + uHeadCol * cl.r);\n"
    "#else\n"
    "    vec3 diff = alb * (vAmb * ao + uLampCol * (sm.a * sm.a));\n"
    "#endif\n"
    "#else\n"
    "    float vis = sm.g;\n"
    "#ifdef CARLIGHT\n"
    "    vec3 diff = alb * (vAmb * ao + uSunCol * (ndl * vis) + uLampCol * (sm.a * sm.a) + uHeadCol * cl.r);\n"
    "#else\n"
    "    vec3 diff = alb * (vAmb * ao + uSunCol * (ndl * vis) + uLampCol * (sm.a * sm.a));\n"
    "#endif\n"
    "    float gl = 1.0 - rough;\n"
    "    float sharp = 12.0 + 2400.0 * gl * gl * gl;\n"
    "    vec3 spec = uSunCol * (vis * lobe(R, uSunDir, sharp) * sharp * 0.006 * (0.2 + 0.8 * wet));\n"
    "#endif\n"
    "    float k = fres * (0.3 + 0.7 * wet) * (1.0 - rough * 0.65);\n"
    "#ifdef WET\n"
    "    vec3 col = mix(diff, env * (0.4 + 0.6 * ao), k);\n"
    "#else\n"
    "    vec3 col = mix(diff, env * (0.4 + 0.6 * ao), k) + spec;\n"
    "#endif\n"
    "#ifdef CARLIGHT\n"
    "    col += uTailCol * (cl.g * (0.15 + 0.85 * wet));\n"
    "#endif\n"
    "    col = mix(col, vFog.rgb, vFog.a);\n"
    "    gl_FragColor = finalColor(col);\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Ground receivers: sidewalks, sand, plazas (soft shadows, AO, lamps) */
/* ------------------------------------------------------------------ */
static const char *GROUND_VS =
    GLSL_VS_HEAD
    "varying vec2 vUV;\n"
    "varying vec2 vShUV;\n"
    "varying vec4 vFog;\n"
    "varying vec3 vAlb;\n"
    "varying vec3 vAmb;\n"
    "varying vec4 vSheen;\n"
    "void main() {\n"
    "    vec3 V;\n"
    "    vFog = fogTerm(aPos, V);\n"
    "    vShUV = shadowUV(aPos);\n"
    "    vAlb = aColor.rgb * aColor.rgb;\n"
    "    vAmb = ambient(aNormal, aPos.y);\n"
    "    vec3 R = reflect(-V, aNormal);\n"
    "    float f1 = 1.0 - max(dot(aNormal, V), 0.0);\n"
    "    float f2 = f1 * f1;\n"
    "    vSheen = vec4(skyAmb(R) * (0.25 + 2.5 * f2 * f2 * f1), max(dot(aNormal, uSunDir), 0.0));\n"
    "    vUV = aUV;\n"
    "    gl_Position = uVP * vec4(aPos, 1.0);\n"
    "}\n";

static const char *GROUND_FS =
    GLSL_FS_HEAD
    GLSL_FS_SHADOW
    "uniform sampler2D uTex;\n"
    "uniform vec3 uLampCol;\n"
    "uniform float uSheen;\n"
    "varying vec2 vUV;\n"
    "varying vec2 vShUV;\n"
    "varying vec4 vFog;\n"
    "varying vec3 vAlb;\n"
    "varying vec3 vAmb;\n"
    "varying vec4 vSheen;\n"
    "void main() {\n"
    "    vec4 t = texture2D(uTex, vUV);\n"
    "    vec4 sm = texture2D(uShadow, vShUV);\n"
    "    vec3 alb = t.rgb * t.rgb * vAlb;\n"
    "    vec3 col = alb * (vAmb * sm.b + uSunCol * (vSheen.a * sm.g) + uLampCol * (sm.a * sm.a));\n"
    "    col += vSheen.rgb * (t.a * uSheen * sm.b);\n"
    "    col = mix(col, vFog.rgb, vFog.a);\n"
    "    gl_FragColor = finalColor(col);\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Facades: stucco / glass / lit interiors, probe reflections          */
/* ------------------------------------------------------------------ */
static const char *FACADE_VS =
    GLSL_VS_HEAD
    "varying vec2 vUV;\n"
    "varying vec4 vShH;\n"
    "varying vec3 vR;\n"
    "varying vec4 vAmbF;\n"
    "varying vec3 vTint;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec3 V;\n"
    "    vFog = fogTerm(aPos, V);\n"
    "    vShH = vec4(shadowUV(aPos), aPos.y, max(dot(aNormal, uSunDir), 0.0));\n"
    "    vR = reflect(-V, aNormal);\n"
    "    float f1 = 1.0 - max(dot(aNormal, V), 0.0);\n"
    "    float f2 = f1 * f1;\n"
    "    vTint = aColor.rgb * aColor.rgb;\n"
    "    vAmbF = vec4(ambient(aNormal, aPos.y), 0.08 + 0.92 * f2 * f2 * f1);\n"
    "    vUV = aUV;\n"
    "    gl_Position = uVP * vec4(aPos, 1.0);\n"
    "}\n";

static const char *FACADE_FS =
    GLSL_FS_HEAD
    GLSL_FS_SHADOW
    "uniform sampler2D uTex;\n"
    "uniform samplerCube uEnv;\n"
    "uniform vec3 uFacadeP;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vShH;\n"
    "varying vec3 vR;\n"
    "varying vec4 vAmbF;\n"
    "varying vec3 vTint;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec4 t = texture2D(uTex, vUV);\n"
    "    vec4 sm = texture2D(uShadow, vShH.xy);\n"
    "    float vis = visElev(sm, vShH.z);\n"
    "    vec3 lin = t.rgb * t.rgb;\n"
    "    float glass = clamp((t.a - 0.04) * 8.0, 0.0, 1.0);\n"
    "    float lit = clamp((t.a - 0.50) * 10.0, 0.0, 1.0);\n"
    "    float refl = glass * mix(clamp(t.a * 2.2, 0.0, 1.0), 0.30, lit);\n"
    "    vec3 diff = lin * vTint * (vAmbF.rgb + uSunCol * (vShH.w * vis));\n"
    "    vec3 env = decodeEnv(textureCube(uEnv, vR).rgb) * uFacadeP.z;\n"
    "    vec3 col = mix(diff * (1.0 - lit), env, refl * vAmbF.a);\n"
    "    col += lin * (lit * (t.a - 0.45) * 2.0 * uFacadeP.x);\n"
    "#ifdef GLINT\n"
    "    col += uSunCol * (refl * vis * lobe(normalize(vR), uSunDir, 900.0) * uFacadeP.y);\n"
    "#endif\n"
    "    col = mix(col, vFog.rgb, vFog.a);\n"
    "    gl_FragColor = finalColor(col);\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Props / trunks / roofs: diffuse + sky SH + projected-height shadows */
/* ------------------------------------------------------------------ */
static const char *PROP_VS =
    GLSL_VS_HEAD
    "varying vec2 vUV;\n"
    "varying vec4 vShH;\n"
    "varying vec3 vAmbT;\n"
    "varying vec3 vSunT;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec3 V;\n"
    "    vFog = fogTerm(aPos, V);\n"
    "    vec3 tint = aColor.rgb * aColor.rgb;\n"
    "    vShH = vec4(shadowUV(aPos), aPos.y, 0.0);\n"
    "    vAmbT = ambient(aNormal, aPos.y) * tint;\n"
    "    vSunT = tint * max(dot(aNormal, uSunDir), 0.0);\n"
    "    vUV = aUV;\n"
    "    gl_Position = uVP * vec4(aPos, 1.0);\n"
    "}\n";

static const char *PROP_FS =
    GLSL_FS_HEAD
    GLSL_FS_SHADOW
    "uniform sampler2D uTex;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vShH;\n"
    "varying vec3 vAmbT;\n"
    "varying vec3 vSunT;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec4 t = texture2D(uTex, vUV);\n"
    "    vec4 sm = texture2D(uShadow, vShH.xy);\n"
    "    float vis = visElev(sm, vShH.z);\n"
    "    vec3 lin = t.rgb * t.rgb;\n"
    "    vec3 col = lin * (vAmbT + vSunT * uSunCol * vis);\n"
    "    col = mix(col, vFog.rgb, vFog.a);\n"
    "    gl_FragColor = finalColor(col);\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Ocean: two scrolling normal layers, probe reflection, glitter, surf */
/* ------------------------------------------------------------------ */
static const char *WATER_VS =
    GLSL_VS_HEAD
    "uniform vec4 uWaterScroll;\n"
    "uniform vec4 uWaterSnap;\n"
    "varying vec2 vUV1;\n"
    "varying vec2 vUV2;\n"
    "varying vec3 vV;\n"
    "varying vec4 vFog;\n"
    "varying vec4 vW;\n"
    "void main() {\n"
    "    vec3 V;\n"
    "    vFog = fogTerm(aPos, V);\n"
    "    vV = V;\n"
    "    vUV1 = aPos.xz * 0.045 - uWaterSnap.xy + uWaterScroll.xy;\n"
    "    vUV2 = vec2(dot(aPos.xz, vec2( 0.08161, 0.05300)),\n"
    "                dot(aPos.xz, vec2(-0.06452, 0.09936))) - uWaterSnap.zw + uWaterScroll.zw;\n"
    "    float shore = aPos.x - 36.0;\n"
    "    float dist = length(aPos - uCamPos);\n"
    "    vW = vec4(shore, 1.0 - smoothstep(0.0, 30.0, shore), 1.0 / (1.0 + dist * 0.010), 0.0);\n"
    "    gl_Position = uVP * vec4(aPos, 1.0);\n"
    "}\n";

static const char *WATER_FS =
    GLSL_FS_HEAD
    "uniform sampler2D uNormTex;\n"
    "uniform samplerCube uEnv;\n"
    "uniform vec3 uDeepCol;\n"
    "uniform vec3 uShallowCol;\n"
    "uniform vec3 uFoamCol;\n"
    "uniform mediump float uTime;\n"
    "varying vec2 vUV1;\n"
    "varying vec2 vUV2;\n"
    "varying vec3 vV;\n"
    "varying vec4 vFog;\n"
    "varying vec4 vW;\n"
    "void main() {\n"
    "    vec4 w1 = texture2D(uNormTex, vUV1);\n"
    "    vec4 w2 = texture2D(uNormTex, vUV2);\n"
    "    vec2 nxy = ((w1.rg + w2.rg) - 1.0) * (0.62 * vW.z + 0.03);\n"
    "    vec3 N = normalize(vec3(nxy.x, 1.0, nxy.y));\n"
    "    vec3 V = normalize(vV);\n"
    "    float f1 = 1.0 - max(dot(N, V), 0.0);\n"
    "    float f2 = f1 * f1;\n"
    "    float fres = 0.02 + 0.98 * f2 * f2 * f1;\n"
    "    vec3 R = reflect(-V, N);\n"
    "    R.y = abs(R.y);\n"
    "    vec3 env = decodeEnv(textureCube(uEnv, R).rgb);\n"
    "    vec3 body = mix(uDeepCol, uShallowCol, vW.y) * (0.75 + 0.5 * w1.b);\n"
    "    vec3 col = mix(body, env, fres);\n"
    "    col += uSunCol * (lobe(R, uSunDir, 1400.0) * 3.0 + lobe(R, uSunDir, 160.0) * 0.10);\n"
    "#ifdef FOAM\n"
    "    float wave = sin(vW.x * 0.55 - uTime * 1.3 + w2.b * 2.5);\n"
    "    float foam = smoothstep(0.55, 0.95, wave) * (1.0 - smoothstep(0.0, 9.0, vW.x));\n"
    "    foam = max(foam, 1.0 - smoothstep(0.0, 1.8, vW.x + w1.b * 1.4));\n"
    "    col = mix(col, uFoamCol, clamp(foam * (0.55 + 0.45 * w2.b), 0.0, 1.0) * 0.85);\n"
    "#endif\n"
    "    col = mix(col, vFog.rgb, vFog.a);\n"
    "    gl_FragColor = finalColor(col);\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Palm fronds: alpha test / alpha-to-coverage, translucency, sway     */
/* ------------------------------------------------------------------ */
static const char *FROND_VS =
    GLSL_VS_HEAD
    "uniform mediump float uTime;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vShH;\n"
    "varying vec3 vAmbT;\n"
    "varying vec3 vTint;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    float sway = aColor.a;\n"
    "    float w = sin(uTime * 1.35 + aPos.z * 0.13 + aPos.x * 0.19);\n"
    "    vec3 p = aPos + vec3(w * 0.16, cos(uTime * 1.8 + aPos.z * 0.21) * 0.05, w * 0.09) * sway;\n"
    "    vec3 V;\n"
    "    vFog = fogTerm(p, V);\n"
    "    vec3 N = aNormal;\n"
    "    float lit = dot(N, uSunDir) * sign(dot(N, V) + 0.0001);\n"
    "    float s = max(dot(-V, uSunDir), 0.0);\n"
    "    float trans = max(-lit, 0.0) * 0.55 + s * s * s * 0.65;\n"
    "    vShH = vec4(shadowUV(p), p.y, max(lit, 0.0) + trans);\n"
    "    vTint = aColor.rgb * aColor.rgb;\n"
    "    vAmbT = (skyAmb(N) + skyAmb(-N)) * 0.5 * vTint + uUpLight.rgb * (exp2(-p.y * uUpLight.w) * 0.6) * vTint;\n"
    "    vUV = aUV;\n"
    "    gl_Position = uVP * vec4(p, 1.0);\n"
    "}\n";

static const char *FROND_FS =
    GLSL_FS_HEAD
    GLSL_FS_SHADOW
    "uniform sampler2D uTex;\n"
    "uniform float uAlphaRef;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vShH;\n"
    "varying vec3 vAmbT;\n"
    "varying vec3 vTint;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec4 t = texture2D(uTex, vUV);\n"
    "    if (t.a < uAlphaRef) discard;\n"
    "    vec4 sm = texture2D(uShadow, vShH.xy);\n"
    "    float vis = visElev(sm, vShH.z + 0.3);\n"
    "    vec3 lin = t.rgb * t.rgb;\n"
    "    vec3 col = lin * (vAmbT + vTint * uSunCol * (vShH.w * vis));\n"
    "    col = mix(col, vFog.rgb, vFog.a);\n"
    "    gl_FragColor = vec4(tonemap(col), clamp((t.a - 0.5) * 3.0 + 0.5, 0.0, 1.0));\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Cars: clearcoat paint, glass, chrome, rubber; lit by lamps          */
/* ------------------------------------------------------------------ */
static const char *CAR_VS =
    GLSL_VS_HEAD
    "uniform mat4 uMVP;\n"
    "uniform mat4 uModel;\n"
    "uniform vec3 uTintColor;\n"
    "uniform float uTintAmount;\n"
    "uniform vec4 uLampPos[4];\n"
    "uniform mediump vec3 uLampCol;\n"
    "varying vec3 vN;\n"
    "varying vec3 vV;\n"
    "varying vec3 vAlb;\n"
    "varying vec2 vMat;\n"
    "varying vec3 vAmb;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec3 wp = (uModel * vec4(aPos, 1.0)).xyz;\n"
    "    vec3 N = normalize((uModel * vec4(aNormal, 0.0)).xyz);\n"
    "    vec3 V;\n"
    "    vFog = fogTerm(wp, V);\n"
    "    vV = V;\n"
    "    vN = N;\n"
    "    vec3 base = aColor.rgb * aColor.rgb;\n"
    "    vAlb = base * mix(vec3(1.0), uTintColor * uTintColor, aColor.a * uTintAmount);\n"
    "    vMat = aUV;\n"
    "    vec3 lamp = vec3(0.0);\n"
    /* empty first slot: lamps off or a far car (uniform branch) */
    "    if (uLampPos[0].w > 0.0) {\n"
    "        for (int i = 0; i < 4; ++i) {\n"
    "            vec3 L = uLampPos[i].xyz - wp;\n"
    "            float d2 = dot(L, L);\n"
    "            lamp += uLampCol * (uLampPos[i].w * max(dot(N, L), 0.0) * inversesqrt(d2) / (d2 * 0.04 + 1.0));\n"
    "        }\n"
    "    }\n"
    "    float occl = 0.45 + 0.55 * clamp(N.y + 0.7, 0.0, 1.0);\n"
    "    vAmb = ambient(N, wp.y) * occl + lamp;\n"
    "    gl_Position = uMVP * vec4(aPos, 1.0);\n"
    "}\n";

static const char *CAR_FS =
    GLSL_FS_HEAD
    "uniform samplerCube uEnv;\n"
    "uniform float uEnvBoost;\n"
    "uniform float uCarVis;\n"
    "varying vec3 vN;\n"
    "varying vec3 vV;\n"
    "varying vec3 vAlb;\n"
    "varying vec2 vMat;\n"
    "varying vec3 vAmb;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec3 N = normalize(vN);\n"
    "    vec3 V = normalize(vV);\n"
    "    vec3 R = reflect(-V, N);\n"
    "    float gloss = vMat.y;\n"
    "    float mk = clamp((vMat.x - 0.75) * 5.0, 0.0, 1.0);\n"
    "    float vis = uCarVis;\n"
    "    float ndl = max(dot(N, uSunDir), 0.0);\n"
    "    float f1 = 1.0 - max(dot(N, V), 0.0);\n"
    "    float f2 = f1 * f1;\n"
    "    float fres = f2 * f2 * f1;\n"
    "    vec3 env = decodeEnv(textureCube(uEnv, R, (1.0 - gloss) * 6.0).rgb) * uEnvBoost;\n"
    "    env *= clamp(R.y * 2.5 + 1.0, 0.3, 1.0);\n"
    "    vec3 F0 = mix(vec3(0.04), vAlb, mk);\n"
    "    vec3 F = (F0 + (vec3(1.0) - F0) * fres) * gloss;\n"
    "    vec3 diff = vAlb * (1.0 - mk) * (vAmb + uSunCol * (ndl * vis));\n"
    "    float sharp = 30.0 + 3800.0 * gloss * gloss;\n"
    "    vec3 spec = uSunCol * (vis * lobe(R, uSunDir, sharp) * sharp * 0.004);\n"
    "    vec3 col = diff * (vec3(1.0) - F) + (env + spec) * F;\n"
    "    col = mix(col, vFog.rgb, vFog.a);\n"
    "    gl_FragColor = finalColor(col);\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Emissive geometry (neon tubes, lamp heads, signals, car lights)     */
/* ------------------------------------------------------------------ */
static const char *EMISSIVE_VS =
    GLSL_VS_HEAD
    "uniform mat4 uMVP;\n"
    "uniform vec3 uObjOffset;\n"
    "uniform vec3 uTintColor;\n"
    "uniform float uTintAmount;\n"
    "uniform float uDesat;\n"
    "varying vec3 vColor;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec3 V;\n"
    "    vFog = fogTerm(aPos + uObjOffset, V);\n"
    "    vec3 c = mix(aColor.rgb, aColor.rgb * uTintColor, uTintAmount);\n"
    "    vec3 lin = c * c;\n"
    "    float luma = dot(lin, vec3(0.30, 0.59, 0.11));\n"
    "    vColor = mix(lin, vec3(luma), uDesat);\n"
    "    gl_Position = uMVP * vec4(aPos, 1.0);\n"
    "}\n";

static const char *EMISSIVE_FS =
    GLSL_FS_HEAD
    "uniform float uEmis;\n"
    "uniform float uEmisMask;\n"
    "varying vec3 vColor;\n"
    "varying vec4 vFog;\n"
    "void main() {\n"
    "    vec3 col = vColor * uEmis;\n"
    "    col = mix(col, vFog.rgb, vFog.a * 0.6);\n"
    "    gl_FragColor = vec4(tonemap(col), uEmisMask * (1.0 - vFog.a * 0.6));\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Additive / blended sprites (halos, sun disc, car light cones, blobs) */
/* ------------------------------------------------------------------ */
static const char *GLOW_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "attribute vec2 aUV;\n"
    "attribute vec4 aColor;\n"
    "uniform mat4 uMVP;\n"
    "uniform vec3 uCamPos;\n"
    "uniform vec3 uObjOffset;\n"
    "uniform float uFogDensity;\n"
    "uniform vec3 uTintColor;\n"
    "uniform float uTintAmount;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vColor;\n"
    "void main() {\n"
    "    float dist = length(uCamPos - (aPos + uObjOffset));\n"
    "    float fogAmt = clamp(1.0 - exp(-dist * uFogDensity), 0.0, 1.0);\n"
    "    float fade = 1.0 - fogAmt * 0.78;\n"
    "    vColor = vec4(mix(aColor.rgb, aColor.rgb * uTintColor, uTintAmount), aColor.a * fade);\n"
    "    vUV = aUV;\n"
    "    gl_Position = uMVP * vec4(aPos, 1.0);\n"
    "}\n";

/* Camera-facing billboard halos: center in aPos, radius in aNormal.x */
static const char *HALO_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "attribute vec3 aNormal;\n"
    "attribute vec2 aUV;\n"
    "attribute vec4 aColor;\n"
    "uniform mat4 uMVP;\n"
    "uniform vec3 uCamPos;\n"
    "uniform vec3 uCamRight;\n"
    "uniform vec3 uCamUp;\n"
    "uniform float uFogDensity;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vColor;\n"
    "void main() {\n"
    "    vec2 c = aUV * 2.0 - 1.0;\n"
    "    vec3 wp = aPos + (uCamRight * c.x + uCamUp * c.y) * aNormal.x;\n"
    "    float dist = length(uCamPos - aPos);\n"
    "    float fogAmt = clamp(1.0 - exp(-dist * uFogDensity), 0.0, 1.0);\n"
    "    float fade = 1.0 - fogAmt * 0.78;\n"
    "    vColor = vec4(aColor.rgb, aColor.a * fade);\n"
    "    vUV = aUV;\n"
    "    gl_Position = uMVP * vec4(wp, 1.0);\n"
    "}\n";

static const char *GLOW_FS =
    "precision mediump float;\n"
    "uniform float uAlpha;\n"
    "uniform sampler2D uTex;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vColor;\n"
    "void main() {\n"
    "    vec4 g = texture2D(uTex, vUV);\n"
    "    gl_FragColor = vec4(vColor.rgb * g.rgb, vColor.a * g.a * uAlpha);\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Planar projected sun shadow of dynamic objects (cars)               */
/* ------------------------------------------------------------------ */
static const char *PSHADOW_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "uniform mat4 uVP;\n"
    "uniform mat4 uModel;\n"
    "uniform mediump vec3 uSunDir;\n"
    "uniform vec4 uShXf;\n"
    "uniform float uPlaneY;\n"
    "varying vec2 vShUV;\n"
    "varying float vFade;\n"
    "void main() {\n"
    "    vec3 wp = (uModel * vec4(aPos, 1.0)).xyz;\n"
    "    float h = max(wp.y - uPlaneY, 0.0);\n"
    "    vec3 p = wp - uSunDir * (h / max(uSunDir.y, 0.05));\n"
    "    p.y = uPlaneY;\n"
    "    vShUV = (p.xz - uShXf.xy) * uShXf.zw;\n"
    "    vFade = 1.0 / (1.0 + h * 0.30);\n"
    "    gl_Position = uVP * vec4(p, 1.0);\n"
    "}\n";

static const char *PSHADOW_FS =
    "precision mediump float;\n"
    "uniform sampler2D uShadow;\n"
    "uniform float uAlpha;\n"
    "varying vec2 vShUV;\n"
    "varying float vFade;\n"
    "void main() {\n"
    "    float vis = texture2D(uShadow, vShUV).g;\n"
    "    gl_FragColor = vec4(0.0, 0.0, 0.0, uAlpha * vis * (0.45 + 0.55 * vFade));\n"
    "}\n";

/* ------------------------------------------------------------------ */
/* Rain streaks, wrapped around the camera (additive, no bloom mask)   */
/* ------------------------------------------------------------------ */
static const char *RAIN_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "attribute vec2 aUV;\n"
    "attribute vec4 aColor;\n"
    "uniform mat4 uVP;\n"
    "uniform vec3 uCamPos;\n"
    "uniform vec3 uBox;\n"
    "uniform vec3 uFall;\n"
    "uniform vec3 uVel;\n"
    "uniform float uWidth;\n"
    "varying float vA;\n"
    "varying float vT;\n"
    "void main() {\n"
    "    vec3 p = mod(aPos * uBox - uFall - uCamPos, uBox) - uBox * 0.5 + uCamPos;\n"
    "    p += uVel * aUV.x;\n"
    "    vec3 toCam = normalize(uCamPos - p);\n"
    "    vec3 side = normalize(cross(uVel, toCam)) * uWidth;\n"
    "    p += side * aUV.y;\n"
    "    float d = length(uCamPos - p);\n"
    "    vA = aColor.a * clamp(d * 0.6 - 0.4, 0.0, 1.0) * clamp(1.0 - d / (uBox.x * 0.5), 0.0, 1.0);\n"
    "    vT = aUV.x;\n"
    "    gl_Position = uVP * vec4(p, 1.0);\n"
    "}\n";

static const char *RAIN_FS =
    "precision mediump float;\n"
    "uniform vec3 uRainCol;\n"
    "varying float vA;\n"
    "varying float vT;\n"
    "void main() {\n"
    "    float a = vA * (1.0 - abs(vT * 2.0 - 1.0));\n"
    "    gl_FragColor = vec4(uRainCol * a, 0.0);\n"
    "}\n";

#endif /* SHADERS_INCLUDE_SOURCES */

#ifdef SHADERS_INCLUDE_POST

/* ------------------------------------------------------------------ */
/* Post processing                                                      */
/* ------------------------------------------------------------------ */
static const char *POST_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "uniform vec2 uNoiseScale;\n"
    "uniform vec2 uNoiseOfs;\n"
    "varying vec2 vUV;\n"
    "varying vec2 vNoiseUV;\n"
    "void main() {\n"
    "    vUV = aPos.xy * 0.5 + 0.5;\n"
    "    vNoiseUV = vUV * uNoiseScale + uNoiseOfs;\n"
    "    gl_Position = vec4(aPos.xy, 0.0, 1.0);\n"
    "}\n";

/* 4 bilinear taps = 4x4 box (used for 1/4 downsampling) */
static const char *DOWN_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "uniform vec2 uTexel;\n"
    "uniform vec2 uUVScale;\n"
    "varying vec2 vUV0;\n"
    "varying vec2 vUV1;\n"
    "varying vec2 vUV2;\n"
    "varying vec2 vUV3;\n"
    "varying vec2 vUV;\n"
    "void main() {\n"
    "    vec2 uv = aPos.xy * 0.5 + 0.5;\n"
    "    vUV = uv;\n"
    "    vec2 suv = uv * uUVScale;\n"
    "    vUV0 = suv + uTexel * vec2(-1.0, -1.0);\n"
    "    vUV1 = suv + uTexel * vec2( 1.0, -1.0);\n"
    "    vUV2 = suv + uTexel * vec2(-1.0,  1.0);\n"
    "    vUV3 = suv + uTexel * vec2( 1.0,  1.0);\n"
    "    gl_Position = vec4(aPos.xy, 0.0, 1.0);\n"
    "}\n";

/* Bright pass: rgb = bloom source (scene * mask), a = sun-shaft source */
static const char *DOWN_BRIGHT_FS =
    "precision mediump float;\n"
    "uniform sampler2D uSrc;\n"
    "uniform vec2 uSunUV;\n"
    "uniform vec2 uAspect;\n"
    "varying vec2 vUV0;\n"
    "varying vec2 vUV1;\n"
    "varying vec2 vUV2;\n"
    "varying vec2 vUV3;\n"
    "varying vec2 vUV;\n"
    "void main() {\n"
    "    vec4 a = texture2D(uSrc, vUV0);\n"
    "    vec4 b = texture2D(uSrc, vUV1);\n"
    "    vec4 c = texture2D(uSrc, vUV2);\n"
    "    vec4 d = texture2D(uSrc, vUV3);\n"
    "    vec3 bloom = (a.rgb * a.a + b.rgb * b.a + c.rgb * c.a + d.rgb * d.a) * 0.25;\n"
    "    vec2 q = (vUV - uSunUV) * uAspect;\n"
    "    float nearSun = 1.0 / (1.0 + dot(q, q) * 12.0);\n"
    "    float ray = dot(bloom, vec3(0.3, 0.59, 0.11)) * nearSun;\n"
    "    gl_FragColor = vec4(bloom, ray);\n"
    "}\n";

static const char *DOWN_FS =
    "precision mediump float;\n"
    "uniform sampler2D uSrc;\n"
    "varying vec2 vUV0;\n"
    "varying vec2 vUV1;\n"
    "varying vec2 vUV2;\n"
    "varying vec2 vUV3;\n"
    "varying vec2 vUV;\n"
    "void main() {\n"
    "    vec4 s = texture2D(uSrc, vUV0) + texture2D(uSrc, vUV1) + texture2D(uSrc, vUV2) + texture2D(uSrc, vUV3);\n"
    "    gl_FragColor = s * 0.25;\n"
    "}\n";

/* 9-tap Gaussian from 5 bilinear fetches */
static const char *BLUR_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "uniform vec2 uDir;\n"
    "varying vec2 vUV0;\n"
    "varying vec2 vUV1;\n"
    "varying vec2 vUV2;\n"
    "varying vec2 vUV3;\n"
    "varying vec2 vUV4;\n"
    "void main() {\n"
    "    vec2 uv = aPos.xy * 0.5 + 0.5;\n"
    "    vUV0 = uv;\n"
    "    vUV1 = uv + uDir * 1.3846;\n"
    "    vUV2 = uv - uDir * 1.3846;\n"
    "    vUV3 = uv + uDir * 3.2308;\n"
    "    vUV4 = uv - uDir * 3.2308;\n"
    "    gl_Position = vec4(aPos.xy, 0.0, 1.0);\n"
    "}\n";

static const char *BLUR_FS =
    "precision mediump float;\n"
    "uniform sampler2D uSrc;\n"
    "varying vec2 vUV0;\n"
    "varying vec2 vUV1;\n"
    "varying vec2 vUV2;\n"
    "varying vec2 vUV3;\n"
    "varying vec2 vUV4;\n"
    "void main() {\n"
    "    vec4 c = texture2D(uSrc, vUV0) * 0.2270;\n"
    "    c += (texture2D(uSrc, vUV1) + texture2D(uSrc, vUV2)) * 0.3162;\n"
    "    c += (texture2D(uSrc, vUV3) + texture2D(uSrc, vUV4)) * 0.0703;\n"
    "    gl_FragColor = c;\n"
    "}\n";

/* Radial light-shaft blur towards the sun (reads bright-pass alpha) */
static const char *RAYS_FS =
    "precision mediump float;\n"
    "uniform sampler2D uSrc;\n"
    "uniform vec2 uSunUV;\n"
    "uniform vec4 uRayP;\n"
    "varying vec2 vUV;\n"
    "varying vec2 vNoiseUV;\n"
    "void main() {\n"
    "    vec2 delta = (uSunUV - vUV) * uRayP.x;\n"
    "    vec2 uv = vUV;\n"
    "    float w = 1.0;\n"
    "    float sum = 0.0;\n"
    "    for (int i = 0; i < 14; ++i) {\n"
    "        uv += delta;\n"
    "        sum += texture2D(uSrc, uv).a * w;\n"
    "        w *= uRayP.y;\n"
    "    }\n"
    "    gl_FragColor = vec4(vec3(sum * uRayP.z), 1.0);\n"
    "}\n";

/*
 * Merge the bloom levels and the shafts (1/4 resolution). The tight level is
 * the bright pass itself, softened here by four bilinear taps (3x3 tent), so
 * it needs no blur passes of its own; the wide level is blurred at 1/8.
 */
static const char *COMBINE_FS =
    "precision mediump float;\n"
    "uniform sampler2D uL1;\n"
    "uniform sampler2D uL2;\n"
    "uniform sampler2D uRays;\n"
    "uniform vec3 uK;\n"
    "uniform vec3 uRayCol;\n"
    "varying vec2 vUV0;\n"
    "varying vec2 vUV1;\n"
    "varying vec2 vUV2;\n"
    "varying vec2 vUV3;\n"
    "varying vec2 vUV;\n"
    "void main() {\n"
    "    vec3 l1 = texture2D(uL1, vUV0).rgb + texture2D(uL1, vUV1).rgb\n"
    "            + texture2D(uL1, vUV2).rgb + texture2D(uL1, vUV3).rgb;\n"
    "    vec3 c = l1 * (0.25 * uK.x) + texture2D(uL2, vUV).rgb * uK.y;\n"
    "    c += uRayCol * (texture2D(uRays, vUV).r * uK.z);\n"
    "    gl_FragColor = vec4(c, 1.0);\n"
    "}\n";

/*
 * Final composite, the one full-resolution post pass, so it is kept short:
 * drawn as a screen grid that carries the vignette per vertex, saturation /
 * contrast / lift / gain folded into one colour matrix on the CPU, bloom
 * strength folded into the combine pass.
 */
static const char *COMPOSITE_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "uniform vec2 uNoiseScale;\n"
    "uniform vec2 uNoiseOfs;\n"
    "uniform float uVig;\n"
    "uniform vec4 uSceneUV;\n"
    "varying vec2 vUV;\n"
    "varying vec2 vSceneUV;\n"
    "varying vec3 vNV;\n"
    "void main() {\n"
    "    vUV = aPos.xy * 0.5 + 0.5;\n"
    "    vSceneUV = vUV * uSceneUV.xy + uSceneUV.zw;\n"
    "    vec2 q = vUV - 0.5;\n"
    "    vNV = vec3(vUV * uNoiseScale + uNoiseOfs, 1.0 - dot(q, q) * uVig);\n"
    "    gl_Position = vec4(aPos.xy, 0.0, 1.0);\n"
    "}\n";

/* GRAIN (quality 2): +-1.25/255 dither from a noise texture, one more fetch
   per screen pixel */
static const char *COMPOSITE_FS =
    "precision mediump float;\n"
    "uniform sampler2D uScene;\n"
    "uniform sampler2D uBloom;\n"
    "uniform sampler2D uNoise;\n"
    "uniform mat3 uColM;\n"
    "uniform vec3 uColO;\n"
    "varying vec2 vUV;\n"
    "varying vec2 vSceneUV;\n"
    "varying vec3 vNV;\n"
    "void main() {\n"
    "    vec3 c = texture2D(uScene, vSceneUV).rgb;\n"
    "    vec3 b = texture2D(uBloom, vUV).rgb;\n"
    "    c += b - c * b;\n"                         /* screen blend */
    "    c = (uColM * c + uColO) * vNV.z;\n"
    "#ifdef GRAIN\n"
    "    c += texture2D(uNoise, vNV.xy).r * (2.5 / 255.0) - (1.25 / 255.0);\n"
    "#endif\n"
    "    gl_FragColor = vec4(c, 1.0);\n"
    "}\n";

/* Plain copy (used when bloom is disabled but the scene is in an FBO) */
static const char *COPY_FS =
    "precision mediump float;\n"
    "uniform sampler2D uScene;\n"
    "varying vec2 vUV;\n"
    "varying vec2 vNoiseUV;\n"
    "void main() {\n"
    "    gl_FragColor = vec4(texture2D(uScene, vUV).rgb, 1.0);\n"
    "}\n";

/* Screen-space additive sprites (lens flare ghosts) */
static const char *FLARE_VS =
    "precision highp float;\n"
    "attribute vec3 aPos;\n"
    "attribute vec2 aUV;\n"
    "attribute vec4 aColor;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vColor;\n"
    "void main() {\n"
    "    vUV = aUV;\n"
    "    vColor = aColor;\n"
    "    gl_Position = vec4(aPos.xy, 0.0, 1.0);\n"
    "}\n";

static const char *FLARE_FS =
    "precision mediump float;\n"
    "uniform sampler2D uTex;\n"
    "varying vec2 vUV;\n"
    "varying vec4 vColor;\n"
    "void main() {\n"
    "    float g = texture2D(uTex, vUV).a;\n"
    "    gl_FragColor = vec4(vColor.rgb * (g * vColor.a), 1.0);\n"
    "}\n";

#endif /* SHADERS_INCLUDE_POST */

#endif /* SHADERS_H */
