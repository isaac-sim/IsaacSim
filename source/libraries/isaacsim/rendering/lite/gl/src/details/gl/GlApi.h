// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#if defined(_WIN32) || defined(__linux__)

#    if defined(_WIN32)
#        define SDL_OPENGL_1_FUNCTION_TYPEDEFS
#        include <SDL3/SDL_opengl.h> // IWYU pragma: export
#    else
#        include <GL/glcorearb.h> // IWYU pragma: export
#    endif

#    define LITE_GL_GL_FUNCTIONS(X)                                                                                    \
        X(ActiveTexture, PFNGLACTIVETEXTUREPROC)                                                                       \
        X(AttachShader, PFNGLATTACHSHADERPROC)                                                                         \
        X(BindBuffer, PFNGLBINDBUFFERPROC)                                                                             \
        X(BindBufferBase, PFNGLBINDBUFFERBASEPROC)                                                                     \
        X(BindBufferRange, PFNGLBINDBUFFERRANGEPROC)                                                                   \
        X(BindFramebuffer, PFNGLBINDFRAMEBUFFERPROC)                                                                   \
        X(BindRenderbuffer, PFNGLBINDRENDERBUFFERPROC)                                                                 \
        X(BindSampler, PFNGLBINDSAMPLERPROC)                                                                           \
        X(BindTexture, PFNGLBINDTEXTUREPROC)                                                                           \
        X(BindVertexArray, PFNGLBINDVERTEXARRAYPROC)                                                                   \
        X(BlendColor, PFNGLBLENDCOLORPROC)                                                                             \
        X(BlendEquationSeparate, PFNGLBLENDEQUATIONSEPARATEPROC)                                                       \
        X(BlendFunc, PFNGLBLENDFUNCPROC)                                                                               \
        X(BlendFuncSeparate, PFNGLBLENDFUNCSEPARATEPROC)                                                               \
        X(BlitFramebuffer, PFNGLBLITFRAMEBUFFERPROC)                                                                   \
        X(BufferData, PFNGLBUFFERDATAPROC)                                                                             \
        X(BufferSubData, PFNGLBUFFERSUBDATAPROC)                                                                       \
        X(CheckFramebufferStatus, PFNGLCHECKFRAMEBUFFERSTATUSPROC)                                                     \
        X(Clear, PFNGLCLEARPROC)                                                                                       \
        X(ClearColor, PFNGLCLEARCOLORPROC)                                                                             \
        X(ClearDepth, PFNGLCLEARDEPTHPROC)                                                                             \
        X(ClearDepthf, PFNGLCLEARDEPTHFPROC)                                                                           \
        X(ColorMask, PFNGLCOLORMASKPROC)                                                                               \
        X(CompileShader, PFNGLCOMPILESHADERPROC)                                                                       \
        X(CompressedTexImage2D, PFNGLCOMPRESSEDTEXIMAGE2DPROC)                                                         \
        X(CopyTexImage2D, PFNGLCOPYTEXIMAGE2DPROC)                                                                     \
        X(CreateProgram, PFNGLCREATEPROGRAMPROC)                                                                       \
        X(CreateShader, PFNGLCREATESHADERPROC)                                                                         \
        X(CullFace, PFNGLCULLFACEPROC)                                                                                 \
        X(DeleteBuffers, PFNGLDELETEBUFFERSPROC)                                                                       \
        X(DeleteFramebuffers, PFNGLDELETEFRAMEBUFFERSPROC)                                                             \
        X(DeleteProgram, PFNGLDELETEPROGRAMPROC)                                                                       \
        X(DeleteRenderbuffers, PFNGLDELETERENDERBUFFERSPROC)                                                           \
        X(DeleteShader, PFNGLDELETESHADERPROC)                                                                         \
        X(DeleteTextures, PFNGLDELETETEXTURESPROC)                                                                     \
        X(DeleteVertexArrays, PFNGLDELETEVERTEXARRAYSPROC)                                                             \
        X(DepthFunc, PFNGLDEPTHFUNCPROC)                                                                               \
        X(DepthMask, PFNGLDEPTHMASKPROC)                                                                               \
        X(DepthRange, PFNGLDEPTHRANGEPROC)                                                                             \
        X(DepthRangef, PFNGLDEPTHRANGEFPROC)                                                                           \
        X(Disable, PFNGLDISABLEPROC)                                                                                   \
        X(DrawArrays, PFNGLDRAWARRAYSPROC)                                                                             \
        X(DrawBuffer, PFNGLDRAWBUFFERPROC)                                                                             \
        X(DrawElements, PFNGLDRAWELEMENTSPROC)                                                                         \
        X(DrawElementsBaseVertex, PFNGLDRAWELEMENTSBASEVERTEXPROC)                                                     \
        X(DrawElementsInstanced, PFNGLDRAWELEMENTSINSTANCEDPROC)                                                       \
        X(Enable, PFNGLENABLEPROC)                                                                                     \
        X(EnableVertexAttribArray, PFNGLENABLEVERTEXATTRIBARRAYPROC)                                                   \
        X(Finish, PFNGLFINISHPROC)                                                                                     \
        X(FramebufferRenderbuffer, PFNGLFRAMEBUFFERRENDERBUFFERPROC)                                                   \
        X(FramebufferTexture2D, PFNGLFRAMEBUFFERTEXTURE2DPROC)                                                         \
        X(FrontFace, PFNGLFRONTFACEPROC)                                                                               \
        X(GenBuffers, PFNGLGENBUFFERSPROC)                                                                             \
        X(GenFramebuffers, PFNGLGENFRAMEBUFFERSPROC)                                                                   \
        X(GenRenderbuffers, PFNGLGENRENDERBUFFERSPROC)                                                                 \
        X(GenTextures, PFNGLGENTEXTURESPROC)                                                                           \
        X(GenVertexArrays, PFNGLGENVERTEXARRAYSPROC)                                                                   \
        X(GenerateMipmap, PFNGLGENERATEMIPMAPPROC)                                                                     \
        X(GetBooleanv, PFNGLGETBOOLEANVPROC)                                                                           \
        X(GetError, PFNGLGETERRORPROC)                                                                                 \
        X(GetFloatv, PFNGLGETFLOATVPROC)                                                                               \
        X(GetInteger64i_v, PFNGLGETINTEGER64I_VPROC)                                                                   \
        X(GetIntegeri_v, PFNGLGETINTEGERI_VPROC)                                                                       \
        X(GetIntegerv, PFNGLGETINTEGERVPROC)                                                                           \
        X(GetProgramInfoLog, PFNGLGETPROGRAMINFOLOGPROC)                                                               \
        X(GetProgramiv, PFNGLGETPROGRAMIVPROC)                                                                         \
        X(GetShaderInfoLog, PFNGLGETSHADERINFOLOGPROC)                                                                 \
        X(GetShaderiv, PFNGLGETSHADERIVPROC)                                                                           \
        X(GetString, PFNGLGETSTRINGPROC)                                                                               \
        X(GetUniformBlockIndex, PFNGLGETUNIFORMBLOCKINDEXPROC)                                                         \
        X(GetUniformLocation, PFNGLGETUNIFORMLOCATIONPROC)                                                             \
        X(IsEnabled, PFNGLISENABLEDPROC)                                                                               \
        X(IsFramebuffer, PFNGLISFRAMEBUFFERPROC)                                                                       \
        X(LinkProgram, PFNGLLINKPROGRAMPROC)                                                                           \
        X(MapBufferRange, PFNGLMAPBUFFERRANGEPROC)                                                                     \
        X(PatchParameteri, PFNGLPATCHPARAMETERIPROC)                                                                   \
        X(PixelStorei, PFNGLPIXELSTOREIPROC)                                                                           \
        X(PolygonMode, PFNGLPOLYGONMODEPROC)                                                                           \
        X(PolygonOffset, PFNGLPOLYGONOFFSETPROC)                                                                       \
        X(PrimitiveRestartIndex, PFNGLPRIMITIVERESTARTINDEXPROC)                                                       \
        X(ReadBuffer, PFNGLREADBUFFERPROC)                                                                             \
        X(ReadPixels, PFNGLREADPIXELSPROC)                                                                             \
        X(RenderbufferStorage, PFNGLRENDERBUFFERSTORAGEPROC)                                                           \
        X(RenderbufferStorageMultisample, PFNGLRENDERBUFFERSTORAGEMULTISAMPLEPROC)                                     \
        X(Scissor, PFNGLSCISSORPROC)                                                                                   \
        X(ShaderSource, PFNGLSHADERSOURCEPROC)                                                                         \
        X(TexImage2D, PFNGLTEXIMAGE2DPROC)                                                                             \
        X(TexParameterf, PFNGLTEXPARAMETERFPROC)                                                                       \
        X(TexParameteri, PFNGLTEXPARAMETERIPROC)                                                                       \
        X(Uniform1f, PFNGLUNIFORM1FPROC)                                                                               \
        X(Uniform1i, PFNGLUNIFORM1IPROC)                                                                               \
        X(Uniform1iv, PFNGLUNIFORM1IVPROC)                                                                             \
        X(Uniform2f, PFNGLUNIFORM2FPROC)                                                                               \
        X(Uniform3fv, PFNGLUNIFORM3FVPROC)                                                                             \
        X(Uniform4f, PFNGLUNIFORM4FPROC)                                                                               \
        X(Uniform4fv, PFNGLUNIFORM4FVPROC)                                                                             \
        X(UniformBlockBinding, PFNGLUNIFORMBLOCKBINDINGPROC)                                                           \
        X(UniformMatrix3fv, PFNGLUNIFORMMATRIX3FVPROC)                                                                 \
        X(UniformMatrix4fv, PFNGLUNIFORMMATRIX4FVPROC)                                                                 \
        X(UnmapBuffer, PFNGLUNMAPBUFFERPROC)                                                                           \
        X(UseProgram, PFNGLUSEPROGRAMPROC)                                                                             \
        X(VertexAttribDivisor, PFNGLVERTEXATTRIBDIVISORPROC)                                                           \
        X(VertexAttribIPointer, PFNGLVERTEXATTRIBIPOINTERPROC)                                                         \
        X(VertexAttribPointer, PFNGLVERTEXATTRIBPOINTERPROC)                                                           \
        X(Viewport, PFNGLVIEWPORTPROC)

#    ifdef __cplusplus
extern "C"
{
#    endif

#    define LITE_GL_DECLARE_GL_FUNCTION(name, type) extern type lite_gl_gl##name;
    LITE_GL_GL_FUNCTIONS(LITE_GL_DECLARE_GL_FUNCTION)
#    undef LITE_GL_DECLARE_GL_FUNCTION

    int liteGlGlLoad(void);

#    ifdef __cplusplus
}
#    endif

// Each OpenGL entry point name maps to the function pointer liteGlGlLoad resolves, so callers keep the OpenGL names.
// NOLINTBEGIN(readability-identifier-naming)
#    define glActiveTexture lite_gl_glActiveTexture
#    define glAttachShader lite_gl_glAttachShader
#    define glBindBuffer lite_gl_glBindBuffer
#    define glBindBufferBase lite_gl_glBindBufferBase
#    define glBindBufferRange lite_gl_glBindBufferRange
#    define glBindFramebuffer lite_gl_glBindFramebuffer
#    define glBindRenderbuffer lite_gl_glBindRenderbuffer
#    define glBindSampler lite_gl_glBindSampler
#    define glBindTexture lite_gl_glBindTexture
#    define glBindVertexArray lite_gl_glBindVertexArray
#    define glBlendColor lite_gl_glBlendColor
#    define glBlendEquationSeparate lite_gl_glBlendEquationSeparate
#    define glBlendFunc lite_gl_glBlendFunc
#    define glBlendFuncSeparate lite_gl_glBlendFuncSeparate
#    define glBlitFramebuffer lite_gl_glBlitFramebuffer
#    define glBufferData lite_gl_glBufferData
#    define glBufferSubData lite_gl_glBufferSubData
#    define glCheckFramebufferStatus lite_gl_glCheckFramebufferStatus
#    define glClear lite_gl_glClear
#    define glClearColor lite_gl_glClearColor
#    define glClearDepth lite_gl_glClearDepth
#    define glClearDepthf lite_gl_glClearDepthf
#    define glColorMask lite_gl_glColorMask
#    define glCompileShader lite_gl_glCompileShader
#    define glCompressedTexImage2D lite_gl_glCompressedTexImage2D
#    define glCopyTexImage2D lite_gl_glCopyTexImage2D
#    define glCreateProgram lite_gl_glCreateProgram
#    define glCreateShader lite_gl_glCreateShader
#    define glCullFace lite_gl_glCullFace
#    define glDeleteBuffers lite_gl_glDeleteBuffers
#    define glDeleteFramebuffers lite_gl_glDeleteFramebuffers
#    define glDeleteProgram lite_gl_glDeleteProgram
#    define glDeleteRenderbuffers lite_gl_glDeleteRenderbuffers
#    define glDeleteShader lite_gl_glDeleteShader
#    define glDeleteTextures lite_gl_glDeleteTextures
#    define glDeleteVertexArrays lite_gl_glDeleteVertexArrays
#    define glDepthFunc lite_gl_glDepthFunc
#    define glDepthMask lite_gl_glDepthMask
#    define glDepthRange lite_gl_glDepthRange
#    define glDepthRangef lite_gl_glDepthRangef
#    define glDisable lite_gl_glDisable
#    define glDrawArrays lite_gl_glDrawArrays
#    define glDrawBuffer lite_gl_glDrawBuffer
#    define glDrawElements lite_gl_glDrawElements
#    define glDrawElementsBaseVertex lite_gl_glDrawElementsBaseVertex
#    define glDrawElementsInstanced lite_gl_glDrawElementsInstanced
#    define glEnable lite_gl_glEnable
#    define glEnableVertexAttribArray lite_gl_glEnableVertexAttribArray
#    define glFinish lite_gl_glFinish
#    define glFramebufferRenderbuffer lite_gl_glFramebufferRenderbuffer
#    define glFramebufferTexture2D lite_gl_glFramebufferTexture2D
#    define glFrontFace lite_gl_glFrontFace
#    define glGenBuffers lite_gl_glGenBuffers
#    define glGenFramebuffers lite_gl_glGenFramebuffers
#    define glGenRenderbuffers lite_gl_glGenRenderbuffers
#    define glGenTextures lite_gl_glGenTextures
#    define glGenVertexArrays lite_gl_glGenVertexArrays
#    define glGenerateMipmap lite_gl_glGenerateMipmap
#    define glGetBooleanv lite_gl_glGetBooleanv
#    define glGetError lite_gl_glGetError
#    define glGetFloatv lite_gl_glGetFloatv
#    define glGetInteger64i_v lite_gl_glGetInteger64i_v
#    define glGetIntegeri_v lite_gl_glGetIntegeri_v
#    define glGetIntegerv lite_gl_glGetIntegerv
#    define glGetProgramInfoLog lite_gl_glGetProgramInfoLog
#    define glGetProgramiv lite_gl_glGetProgramiv
#    define glGetShaderInfoLog lite_gl_glGetShaderInfoLog
#    define glGetShaderiv lite_gl_glGetShaderiv
#    define glGetString lite_gl_glGetString
#    define glGetUniformBlockIndex lite_gl_glGetUniformBlockIndex
#    define glGetUniformLocation lite_gl_glGetUniformLocation
#    define glIsEnabled lite_gl_glIsEnabled
#    define glIsFramebuffer lite_gl_glIsFramebuffer
#    define glLinkProgram lite_gl_glLinkProgram
#    define glMapBufferRange lite_gl_glMapBufferRange
#    define glPatchParameteri lite_gl_glPatchParameteri
#    define glPixelStorei lite_gl_glPixelStorei
#    define glPolygonMode lite_gl_glPolygonMode
#    define glPolygonOffset lite_gl_glPolygonOffset
#    define glPrimitiveRestartIndex lite_gl_glPrimitiveRestartIndex
#    define glReadBuffer lite_gl_glReadBuffer
#    define glReadPixels lite_gl_glReadPixels
#    define glRenderbufferStorage lite_gl_glRenderbufferStorage
#    define glRenderbufferStorageMultisample lite_gl_glRenderbufferStorageMultisample
#    define glScissor lite_gl_glScissor
#    define glShaderSource lite_gl_glShaderSource
#    define glTexImage2D lite_gl_glTexImage2D
#    define glTexParameterf lite_gl_glTexParameterf
#    define glTexParameteri lite_gl_glTexParameteri
#    define glUniform1f lite_gl_glUniform1f
#    define glUniform1i lite_gl_glUniform1i
#    define glUniform1iv lite_gl_glUniform1iv
#    define glUniform2f lite_gl_glUniform2f
#    define glUniform3fv lite_gl_glUniform3fv
#    define glUniform4f lite_gl_glUniform4f
#    define glUniform4fv lite_gl_glUniform4fv
#    define glUniformBlockBinding lite_gl_glUniformBlockBinding
#    define glUniformMatrix3fv lite_gl_glUniformMatrix3fv
#    define glUniformMatrix4fv lite_gl_glUniformMatrix4fv
#    define glUnmapBuffer lite_gl_glUnmapBuffer
#    define glUseProgram lite_gl_glUseProgram
#    define glVertexAttribDivisor lite_gl_glVertexAttribDivisor
#    define glVertexAttribIPointer lite_gl_glVertexAttribIPointer
#    define glVertexAttribPointer lite_gl_glVertexAttribPointer
#    define glViewport lite_gl_glViewport
// NOLINTEND(readability-identifier-naming)

#elif defined(NUSD_DESKTOP_GL)
#    ifdef __APPLE__
#        define GL_SILENCE_DEPRECATION
#        include <OpenGL/gl3.h> // IWYU pragma: export
#        include <OpenGL/gl3ext.h> // IWYU pragma: export
#    else
#        include <GL/gl.h> // IWYU pragma: export
#        include <GL/glext.h> // IWYU pragma: export
#    endif
#elif defined(ISAACSIM_LITE_GL_USE_GLCOREARB_HEADERS)
#    define GL_GLEXT_PROTOTYPES 1
#    include <GL/glcorearb.h> // IWYU pragma: export
#else
// gl32.h defines GL_APIENTRY, which the extension declarations require.
// clang-format off
#    include <GLES3/gl32.h> // IWYU pragma: export
#    include <GLES2/gl2ext.h> // IWYU pragma: export
// clang-format on
#endif
