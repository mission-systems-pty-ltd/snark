// Copyright (c) 2017 The University of Sydney

/// @author Navid Pirmarzdashti

#include <cstddef>
#include "mesh_shader.h"

namespace snark { namespace graphics { namespace qopengl {

static const char *vertex_shader_source = R"(
    #version 130
    in vec3 vertex;
    in vec3 normal;
    in vec4 vertex_color;
    in vec2 vertex_uv;
    uniform mat4 view_transform;
    uniform mat4 model_transform;
    uniform mat3 normal_transform;
    out vec3 camera_normal;
    out vec4 interpolated_color;
    out vec2 uv;
    void main() {
       gl_Position = view_transform * model_transform * vec4( vertex, 1 );
       camera_normal = normal_transform * normal;
       interpolated_color = vertex_color;
       uv = vertex_uv;
    }
)";

// headlight: light comes from the camera, slightly from above and from the left, so that faces facing the camera are distinguishable
// both sides of a face are lit the same, since cad models often have inconsistent face winding or are not closed
static const char *fragment_shader_source = R"(
    #version 130
    in vec3 camera_normal;
    in vec4 interpolated_color;
    in vec2 uv;
    uniform vec4 color;
    uniform bool override_color;
    uniform bool textured;
    uniform sampler2D sampler;
    uniform bool lit;
    out highp vec4 frag_color;
    void main() {
       vec4 c = override_color ? color : textured ? texture( sampler, uv ) * interpolated_color : interpolated_color;
       if( !lit ) { frag_color = c; return; }
       float diffuse = length( camera_normal ) > 0 ? abs( dot( normalize( camera_normal ), normalize( vec3( -0.3, 0.5, 1 ) ) ) ) : 1;
       frag_color = vec4( c.rgb * ( 0.25 + 0.75 * diffuse ), c.a );
    }
)";

mesh_shader::mesh_shader() { model_transform.setToIdentity(); }

mesh_shader::~mesh_shader() { clear(); }

void mesh_shader::clear()
{
    destroy();
    meshes.clear();
}

void mesh_shader::init()
{
    initializeOpenGLFunctions();
    program.addShaderFromSourceCode( QOpenGLShader::Vertex, vertex_shader_source );
    program.addShaderFromSourceCode( QOpenGLShader::Fragment, fragment_shader_source );
    program.bindAttributeLocation( "vertex", 0 );
    program.bindAttributeLocation( "normal", 1 );
    program.bindAttributeLocation( "vertex_color", 2 );
    program.bindAttributeLocation( "vertex_uv", 3 );
    program.link();
    program.bind();
    view_transform_location = program.uniformLocation( "view_transform" );
    model_transform_location = program.uniformLocation( "model_transform" );
    normal_transform_location = program.uniformLocation( "normal_transform" );
    color_location = program.uniformLocation( "color" );
    lit_location = program.uniformLocation( "lit" );
    override_color_location = program.uniformLocation( "override_color" );
    textured_location = program.uniformLocation( "textured" );
    sampler_location = program.uniformLocation( "sampler" );
    program.release();
    for( auto& j : meshes ) { j->init(); }
}

void mesh_shader::paint( const QMatrix4x4& transform_matrix, const QMatrix4x4& view_matrix )
{
    if( !visible ) { return; }
    program.bind();
    program.setUniformValue( view_transform_location, transform_matrix );
    program.setUniformValue( model_transform_location, model_transform );
    program.setUniformValue( normal_transform_location, ( view_matrix * model_transform ).normalMatrix() );
    program.setUniformValue( color_location, color );
    program.setUniformValue( override_color_location, override_color );
    program.setUniformValue( sampler_location, 0 );
    glEnable( GL_DEPTH_TEST );
    glDepthFunc( GL_LEQUAL ); // widget uses GL_ALWAYS for points, lines, etc; models need proper occlusion
    for( auto& j : meshes )
    {
        program.setUniformValue( lit_location, j->primitive() == GL_TRIANGLES );
        program.setUniformValue( textured_location, bool( j->_texture ) );
        if( j->_texture ) { j->_texture->bind( 0 ); }
        j->paint();
        if( j->_texture ) { j->_texture->release( 0 ); }
    }
    glDepthFunc( GL_ALWAYS );
    glDisable( GL_DEPTH_TEST );
    program.release();
}

void mesh_shader::destroy() { for( auto& i : meshes ) { i->destroy(); } }

QMatrix4x4 mesh_shader::transform( const Eigen::Vector3d& position, const QQuaternion& orientation, double scale, bool flip )
{
    QMatrix4x4 m; // qt post-multiplies, i.e. the last operation below is applied to the model first
    m.translate( QVector3D( position.x(), position.y(), position.z() ) );
    m.rotate( orientation );
    if( flip ) { m.rotate( 180, 1, 0, 0 ); }
    m.scale( scale );
    return m;
}

void mesh_shader::update_transform( const Eigen::Vector3d& position, const QQuaternion& orientation, double scale, bool flip ) { model_transform = transform( position, orientation, scale, flip ); }

mesh::mesh() {}

mesh::~mesh() {}

void mesh::init()
{
    if( _initialised ) { return; }
    initializeOpenGLFunctions();
    _vao.create();
    QOpenGLVertexArrayObject::Binder binder( &_vao );
    _vbo.create();
    _vbo.setUsagePattern( QOpenGLBuffer::StaticDraw );
    _vbo.bind();
    glEnableVertexAttribArray( 0 );
    glEnableVertexAttribArray( 1 );
    glEnableVertexAttribArray( 2 );
    glEnableVertexAttribArray( 3 );
    glVertexAttribPointer( 0, 3, GL_FLOAT, GL_FALSE, sizeof( mesh_vertex_t ), reinterpret_cast< void* >( offsetof( mesh_vertex_t, position ) ) );
    glVertexAttribPointer( 1, 3, GL_FLOAT, GL_FALSE, sizeof( mesh_vertex_t ), reinterpret_cast< void* >( offsetof( mesh_vertex_t, normal ) ) );
    glVertexAttribPointer( 2, 4, GL_FLOAT, GL_FALSE, sizeof( mesh_vertex_t ), reinterpret_cast< void* >( offsetof( mesh_vertex_t, color ) ) );
    glVertexAttribPointer( 3, 2, GL_FLOAT, GL_FALSE, sizeof( mesh_vertex_t ), reinterpret_cast< void* >( offsetof( mesh_vertex_t, uv ) ) );
    _ibo.create();
    _ibo.setUsagePattern( QOpenGLBuffer::StaticDraw );
    _ibo.bind(); // element array buffer binding is part of vao state
    _vbo.release();
    _initialised = true;
}

void mesh::update( const std::vector< mesh_vertex_t >& vertices, const std::vector< GLuint >& indices, GLenum primitive, const std::shared_ptr< QOpenGLTexture >& texture )
{
    _texture = texture;
    init();
    QOpenGLVertexArrayObject::Binder binder( &_vao );
    _vbo.bind();
    _vbo.allocate( vertices.data(), vertices.size() * sizeof( mesh_vertex_t ) );
    _vbo.release();
    _ibo.bind();
    _ibo.allocate( indices.data(), indices.size() * sizeof( GLuint ) );
    _size = indices.size();
    _primitive = primitive;
}

void mesh::paint()
{
    if( !visible || _size == 0 ) { return; }
    QOpenGLVertexArrayObject::Binder binder( &_vao );
    glDrawElements( _primitive, _size, GL_UNSIGNED_INT, nullptr );
}

void mesh::destroy()
{
    if( !_initialised ) { return; } // e.g. already destroyed by widget::cleanup(), when gl context was current
    _texture.reset(); // the last mesh sharing the texture destroys it, while gl context is current
    _ibo.destroy();
    _vbo.destroy();
    _vao.destroy();
    _initialised = false;
}

} } } // namespace snark { namespace graphics { namespace qopengl {
