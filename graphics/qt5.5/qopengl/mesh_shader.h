// Copyright (c) 2017 The University of Sydney

/// @author Navid Pirmarzdashti

#pragma once

#include <QOpenGLShaderProgram>
#include <QOpenGLFunctions>
#include <QOpenGLBuffer>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLFramebufferObject>
#include <vector>
#include <memory>
#include <QPainter>
#include <QQuaternion>
#include <Eigen/Core>
#include <assimp/scene.h>

/*
 * TODO
 *  rename model* to mesh*, except for model importer
 *  add subclass model_mesh for rendering assimp model
 *      if possible, use pointer to vertex,normal etc directly and avoid copying or storing duplicate
 *          in that case importer is lifetime part of model
 *          rename model importer to model which also implements rendering?
*/

namespace snark { namespace graphics { namespace qopengl {

typedef aiVector3D mesh_vertex_t;

/// model vertex has a 3d point and its normalized texture position
struct mesh_data
{
    Eigen::Vector3f* vertices{nullptr};
    Eigen::Vector3f* normals{nullptr};
    unsigned size{0};
    unsigned int* faces{nullptr};
    unsigned faces_size{0};
    //Eigen::Vector2f texture_coords
//     model_vertex(float x,float y,float z,float ox,float oy);
    // material index?
};
/*
 * x mesh_data -> mesh
 * x mesh -> model
 * x mesh_shader -> model_shader
 * x each model has one transform and multiple meshes
 * x each mesh has one material? -> material should go with vertex data
 *          that wouldn't work, 
 *      alt1 -> bind and run program for each transform
 *      alt2 -> one transform per mesh; user updates all meshes (may have their own node structure)
 *      *** alt3 -> apply transform to shader only, good trick for now! one shader per part if necessary as we need one reader to get pos,ori anyway
 */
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
    bool visible;
    void update( const mesh_vertex_t* data, unsigned size );
    
//     material m;
    
    void init();
    void paint();
    void destroy();
    
    QOpenGLVertexArrayObject vao;
    QOpenGLBuffer vbo;
    
    unsigned size;
    
protected:
    friend class mesh_shader;
    bool _initialised;
//     std::unique_ptr<QOpenGLFramebufferObject> fbo;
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

    /// model to scene transform: translate to position, rotate by orientation, then flip around x axis (if required), then scale
    void update_transform( const Eigen::Vector3d& position, const QQuaternion& orientation, double scale = 1, bool flip = false );

protected:
    friend class widget;
    QOpenGLShaderProgram program;
    int view_transform_location;
//     int sampler_location;
    int model_transform_location;
    QMatrix4x4 model_transform;
    
    //GL context should be set by caller (i.e. gl_widget)
    virtual void init();    //create texture buffer
    virtual void paint(const QMatrix4x4& transform_matrix, const QSize& size);
    virtual void destroy();   //destroy buffer
};

} } } // namespace snark { namespace graphics { namespace qopengl {
