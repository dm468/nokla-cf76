/* tgr_desktop.h — PC test build only: desktop GL through pointers from eglGetProcAddress (in the test binary
 * the plain gl* names are the game's proxy / TinyGL, not libGL).  Generated list; TGR_FN_DEF in one file. */
#include "/usr/include/GL/gl.h"
TGR_EXT __typeof__(glAlphaFunc) *tgr_p_glAlphaFunc;
TGR_EXT __typeof__(glBindTexture) *tgr_p_glBindTexture;
TGR_EXT __typeof__(glBlendFunc) *tgr_p_glBlendFunc;
TGR_EXT __typeof__(glClear) *tgr_p_glClear;
TGR_EXT __typeof__(glClearColor) *tgr_p_glClearColor;
TGR_EXT __typeof__(glClearStencil) *tgr_p_glClearStencil;
TGR_EXT __typeof__(glColorMask) *tgr_p_glColorMask;
TGR_EXT __typeof__(glColorPointer) *tgr_p_glColorPointer;
TGR_EXT __typeof__(glCullFace) *tgr_p_glCullFace;
TGR_EXT __typeof__(glDeleteTextures) *tgr_p_glDeleteTextures;
TGR_EXT __typeof__(glDepthFunc) *tgr_p_glDepthFunc;
TGR_EXT __typeof__(glDepthMask) *tgr_p_glDepthMask;
TGR_EXT __typeof__(glDisable) *tgr_p_glDisable;
TGR_EXT __typeof__(glDrawArrays) *tgr_p_glDrawArrays;
TGR_EXT __typeof__(glDrawElements) *tgr_p_glDrawElements;
TGR_EXT __typeof__(glEnable) *tgr_p_glEnable;
TGR_EXT __typeof__(glEnableClientState) *tgr_p_glEnableClientState;
TGR_EXT __typeof__(glFogf) *tgr_p_glFogf;
TGR_EXT __typeof__(glFogfv) *tgr_p_glFogfv;
TGR_EXT __typeof__(glFrontFace) *tgr_p_glFrontFace;
TGR_EXT __typeof__(glOrtho) *tgr_p_glOrtho;
TGR_EXT __typeof__(glFrustum) *tgr_p_glFrustum;
TGR_EXT __typeof__(glGenTextures) *tgr_p_glGenTextures;
TGR_EXT __typeof__(glGetFloatv) *tgr_p_glGetFloatv;
TGR_EXT __typeof__(glGetString) *tgr_p_glGetString;
TGR_EXT __typeof__(glLightf) *tgr_p_glLightf;
TGR_EXT __typeof__(glLightfv) *tgr_p_glLightfv;
TGR_EXT __typeof__(glLightModelf) *tgr_p_glLightModelf;
TGR_EXT __typeof__(glLightModelfv) *tgr_p_glLightModelfv;
TGR_EXT __typeof__(glLoadIdentity) *tgr_p_glLoadIdentity;
TGR_EXT __typeof__(glLoadMatrixf) *tgr_p_glLoadMatrixf;
TGR_EXT __typeof__(glMaterialf) *tgr_p_glMaterialf;
TGR_EXT __typeof__(glMaterialfv) *tgr_p_glMaterialfv;
TGR_EXT __typeof__(glMatrixMode) *tgr_p_glMatrixMode;
TGR_EXT __typeof__(glMultMatrixf) *tgr_p_glMultMatrixf;
TGR_EXT __typeof__(glNormalPointer) *tgr_p_glNormalPointer;
TGR_EXT __typeof__(glPixelStorei) *tgr_p_glPixelStorei;
TGR_EXT __typeof__(glPolygonOffset) *tgr_p_glPolygonOffset;
TGR_EXT __typeof__(glPopMatrix) *tgr_p_glPopMatrix;
TGR_EXT __typeof__(glPushMatrix) *tgr_p_glPushMatrix;
TGR_EXT __typeof__(glReadPixels) *tgr_p_glReadPixels;
TGR_EXT __typeof__(glRotatef) *tgr_p_glRotatef;
TGR_EXT __typeof__(glScalef) *tgr_p_glScalef;
TGR_EXT __typeof__(glShadeModel) *tgr_p_glShadeModel;
TGR_EXT __typeof__(glStencilFunc) *tgr_p_glStencilFunc;
TGR_EXT __typeof__(glStencilOp) *tgr_p_glStencilOp;
TGR_EXT __typeof__(glTexCoordPointer) *tgr_p_glTexCoordPointer;
TGR_EXT __typeof__(glTexEnvi) *tgr_p_glTexEnvi;
TGR_EXT __typeof__(glTexImage2D) *tgr_p_glTexImage2D;
TGR_EXT __typeof__(glTexParameteri) *tgr_p_glTexParameteri;
TGR_EXT __typeof__(glTranslatef) *tgr_p_glTranslatef;
TGR_EXT __typeof__(glVertexPointer) *tgr_p_glVertexPointer;
TGR_EXT __typeof__(glViewport) *tgr_p_glViewport;
#define TGR_FN_LIST(X) \
    X(AlphaFunc) \
    X(BindTexture) \
    X(BlendFunc) \
    X(Clear) \
    X(ClearColor) \
    X(ClearStencil) \
    X(ColorMask) \
    X(ColorPointer) \
    X(CullFace) \
    X(DeleteTextures) \
    X(DepthFunc) \
    X(DepthMask) \
    X(Disable) \
    X(DrawArrays) \
    X(DrawElements) \
    X(Enable) \
    X(EnableClientState) \
    X(Fogf) \
    X(Fogfv) \
    X(FrontFace) \
    X(Ortho) \
    X(Frustum) \
    X(GenTextures) \
    X(GetFloatv) \
    X(GetString) \
    X(Lightf) \
    X(Lightfv) \
    X(LightModelf) \
    X(LightModelfv) \
    X(LoadIdentity) \
    X(LoadMatrixf) \
    X(Materialf) \
    X(Materialfv) \
    X(MatrixMode) \
    X(MultMatrixf) \
    X(NormalPointer) \
    X(PixelStorei) \
    X(PolygonOffset) \
    X(PopMatrix) \
    X(PushMatrix) \
    X(ReadPixels) \
    X(Rotatef) \
    X(Scalef) \
    X(ShadeModel) \
    X(StencilFunc) \
    X(StencilOp) \
    X(TexCoordPointer) \
    X(TexEnvi) \
    X(TexImage2D) \
    X(TexParameteri) \
    X(Translatef) \
    X(VertexPointer) \
    X(Viewport) \

#define glAlphaFunc tgr_p_glAlphaFunc
#define glBindTexture tgr_p_glBindTexture
#define glBlendFunc tgr_p_glBlendFunc
#define glClear tgr_p_glClear
#define glClearColor tgr_p_glClearColor
#define glClearStencil tgr_p_glClearStencil
#define glColorMask tgr_p_glColorMask
#define glColorPointer tgr_p_glColorPointer
#define glCullFace tgr_p_glCullFace
#define glDeleteTextures tgr_p_glDeleteTextures
#define glDepthFunc tgr_p_glDepthFunc
#define glDepthMask tgr_p_glDepthMask
#define glDisable tgr_p_glDisable
#define glDrawArrays tgr_p_glDrawArrays
#define glDrawElements tgr_p_glDrawElements
#define glEnable tgr_p_glEnable
#define glEnableClientState tgr_p_glEnableClientState
#define glFogf tgr_p_glFogf
#define glFogfv tgr_p_glFogfv
#define glFrontFace tgr_p_glFrontFace
#define glOrtho tgr_p_glOrtho
#define glFrustum tgr_p_glFrustum
#define glGenTextures tgr_p_glGenTextures
#define glGetFloatv tgr_p_glGetFloatv
#define glGetString tgr_p_glGetString
#define glLightf tgr_p_glLightf
#define glLightfv tgr_p_glLightfv
#define glLightModelf tgr_p_glLightModelf
#define glLightModelfv tgr_p_glLightModelfv
#define glLoadIdentity tgr_p_glLoadIdentity
#define glLoadMatrixf tgr_p_glLoadMatrixf
#define glMaterialf tgr_p_glMaterialf
#define glMaterialfv tgr_p_glMaterialfv
#define glMatrixMode tgr_p_glMatrixMode
#define glMultMatrixf tgr_p_glMultMatrixf
#define glNormalPointer tgr_p_glNormalPointer
#define glPixelStorei tgr_p_glPixelStorei
#define glPolygonOffset tgr_p_glPolygonOffset
#define glPopMatrix tgr_p_glPopMatrix
#define glPushMatrix tgr_p_glPushMatrix
#define glReadPixels tgr_p_glReadPixels
#define glRotatef tgr_p_glRotatef
#define glScalef tgr_p_glScalef
#define glShadeModel tgr_p_glShadeModel
#define glStencilFunc tgr_p_glStencilFunc
#define glStencilOp tgr_p_glStencilOp
#define glTexCoordPointer tgr_p_glTexCoordPointer
#define glTexEnvi tgr_p_glTexEnvi
#define glTexImage2D tgr_p_glTexImage2D
#define glTexParameteri tgr_p_glTexParameteri
#define glTranslatef tgr_p_glTranslatef
#define glVertexPointer tgr_p_glVertexPointer
#define glViewport tgr_p_glViewport
#define glOrthof glOrtho
#define glFrustumf glFrustum
void tgr_load_desktop(void);
