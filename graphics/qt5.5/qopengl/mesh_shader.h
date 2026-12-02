// Copyright (c) 2017 The University of Sydney

/// @author Navid Pirmarzdashti

#pragma once

#include <QOpenGLShaderProgram>
#include <QOpenGLFunctions>
#include <QOpenGLBuffer>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLTexture>
#include <vector>
#include <memory>
#include <QMatrix4x4>
#include <QQuaternion>
#include <QVector2D>
#include <QVector3D>
#include <QVector4D>
#include <Eigen/Core>

namespace snark { namespace graphics { namespace qopengl {

/// model vertex: position, normal, colour (rgba, 0 to 1), and texture coordinates, as uploaded to the vertex buffer
struct mesh_vertex_t
{
    QVector3D position;
    QVector3D normal;
    QVector4D color;
    QVector2D uv;
};

/// a mesh paints vertices, normals and one material
/// each model consists of one or more meshes
/// todo? something like:
/// - https://doc.qt.io/qt-6/qtopengl-cube-example.html
/// - https://learnopengl.com/Model-Loading/Mesh
/// more examples (probably more useful than above):
/// - https://stackoverflow.com/questions/45434065/qt3d-how-to-render-a-mesh-in-wireframe-mode-using-qt-c
/// - https://doc.qt.io/qt-5/qt3d-basicshapes-cpp-example.html ... #include <Qt3DExtras/QConeMesh>
/// - https://doc.qt.io/qt-5/qt3d-wireframe-example.html
/// - https://doc.qt.io/GammaRay/gammaray-qt3d-geometry-example.html
/// - https://learnopengl.com/Getting-started/Hello-Triangle
/// - https://catlikecoding.com/unity/tutorials/advanced-rendering/flat-and-wireframe-shading/ (may be less useful)
class mesh : protected QOpenGLFunctions
{
public:
    mesh();
    virtual ~mesh();
    bool visible{true};

    /// set mesh data; gl context should be current
    /// @param primitive GL_POINTS, GL_LINES, or GL_TRIANGLES
    /// @param indices vertex indices of points, lines, or triangles
    /// @param texture optional texture, multiplied by vertex colours; may be shared between meshes
    void update( const std::vector< mesh_vertex_t >& vertices, const std::vector< GLuint >& indices, GLenum primitive, const std::shared_ptr< QOpenGLTexture >& texture = std::shared_ptr< QOpenGLTexture >() );

    GLenum primitive() const { return _primitive; }

    void init();
    void paint();
    void destroy();

protected:
    friend class mesh_shader;
    QOpenGLVertexArrayObject _vao;
    QOpenGLBuffer _vbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer _ibo{QOpenGLBuffer::IndexBuffer};
    GLsizei _size{0}; // number of indices
    GLenum _primitive{GL_TRIANGLES};
    std::shared_ptr< QOpenGLTexture > _texture;
    bool _initialised{false};
};

/// mesh shader only keeps list of meshes to issue init and paint commands
/// each model will add several meshes to the mesh shader
class mesh_shader : protected QOpenGLFunctions
{
public:
    mesh_shader();
    virtual ~mesh_shader();
    void clear();   //delete labels
    std::vector< std::unique_ptr< mesh > > meshes; // std::vector< std::shared_ptr< mesh > > meshes;
    bool visible{true};

    static QVector4D default_color() { return QVector4D( 0.75, 0.75, 0.75, 1 ); } // for models without colours

    QVector4D color{default_color()}; // rgba, 0 to 1; used only if override_color is true
    bool override_color{false}; // if true, use color for all meshes; otherwise use vertex colours, e.g. from model file

    /// model to scene transform: translate to position, rotate by orientation, then flip around x axis (if required), then scale
    static QMatrix4x4 transform( const Eigen::Vector3d& position, const QQuaternion& orientation, double scale = 1, bool flip = false );

    /// set model to scene transform, see transform()
    void update_transform( const Eigen::Vector3d& position, const QQuaternion& orientation, double scale = 1, bool flip = false );

protected:
    friend class widget;
    QOpenGLShaderProgram program;
    int view_transform_location{-1};
    int model_transform_location{-1};
    int normal_transform_location{-1};
    int color_location{-1};
    int lit_location{-1};
    int override_color_location{-1};
    int textured_location{-1};
    int sampler_location{-1};
    QMatrix4x4 model_transform;

    // gl context should be current, i.e. set by caller (i.e. widget)
    virtual void init();
    /// @param transform_matrix scene to clip coordinates, i.e. projection * view
    /// @param view_matrix scene to camera coordinates, used for lighting: the light comes from the camera
    virtual void paint( const QMatrix4x4& transform_matrix, const QMatrix4x4& view_matrix );
    virtual void destroy();
};

} } } // namespace snark { namespace graphics { namespace qopengl {
