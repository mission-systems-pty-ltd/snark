// Copyright (c) 2017 The University of Sydney

/// @author Navid Pirmarzdashti

#include <iostream>
#include <algorithm>
#include <QImageReader>
#include <boost/filesystem.hpp>
#include <boost/optional.hpp>
#include <assimp/material.h>
#include <comma/base/exception.h>
#include "model.h"

namespace snark { namespace graphics { namespace qopengl {

model::model(): _scene( nullptr ) {}

// todo? use qt3d
// - https://stackoverflow.com/questions/72867062/how-can-i-mix-both-qt3d-and-qopengl
// - https://www.linkedin.com/pulse/3d-visualisation-using-qt3d-part-1-guido-piasenza/
void model::load( const std::string& file_name )
{
    // aiProcess_SortByPType: each mesh has only one primitive type: points, lines, or triangles
    // node transforms are applied in make_meshes() rather than with aiProcess_PreTransformVertices, which drops point clouds, e.g. ply without faces
    // aiProcess_GenUVCoords, aiProcess_TransformUVCoords: convert non-uv texture mappings (e.g. spherical) and uv transforms to plain texture coordinates
    _scene = _importer.ReadFile( file_name, aiProcess_Triangulate | aiProcess_GenNormals | aiProcess_JoinIdenticalVertices | aiProcess_SortByPType | aiProcess_GenUVCoords | aiProcess_TransformUVCoords );
    if( !_scene || _scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE || !_scene->mRootNode ) { COMMA_THROW_BRIEF( comma::exception, "failed to import model file: " << file_name << ": " << _importer.GetErrorString() ); }
    _meshes.clear();
    _extents = snark::math::closed_interval< float, 3 >();
    _collect_meshes( _scene->mRootNode, aiMatrix4x4() );
    for( const auto& m: _meshes )
    {
        for( unsigned int j = 0; j < m.first->mNumVertices; ++j )
        {
            const aiVector3D& v = m.second * m.first->mVertices[j];
            _extents.set_hull( Eigen::Vector3f( v.x, v.y, v.z ) );
        }
    }
    if( !_extents ) { COMMA_THROW_BRIEF( comma::exception, "model file has no vertices: " << file_name ); }
    _images.clear();
    const std::string directory = boost::filesystem::path( file_name ).parent_path().string(); // by value: string() refers to the temporary path
    for( unsigned int i = 0; i < _scene->mNumMaterials; ++i )
    {
        aiString path;
        if( _scene->mMaterials[i]->GetTexture( aiTextureType_BASE_COLOR, 0, &path ) != AI_SUCCESS && _scene->mMaterials[i]->GetTexture( aiTextureType_DIFFUSE, 0, &path ) != AI_SUCCESS ) { continue; } // base colour: gltf
        QImage image = _load_image( path.C_Str(), directory );
        if( image.isNull() ) { std::cerr << "view-points: model " << file_name << ": failed to load texture '" << path.C_Str() << "'; showing model without it" << std::endl; continue; }
        _images[i] = image.convertToFormat( QImage::Format_RGBA8888 ).mirrored(); // texture coordinates start at bottom left, qimage rows at top left
    }
}

QImage model::_load_image( const std::string& path, const std::string& directory ) const
{
    if( const aiTexture* t = _scene->GetEmbeddedTexture( path.c_str() ) ) // e.g. glb, fbx, or gltf with data uri
    {
        if( t->mHeight == 0 ) { return QImage::fromData( reinterpret_cast< const uchar* >( t->pcData ), t->mWidth ); } // compressed, e.g. png or jpg; mWidth is size in bytes
        QImage image( t->mWidth, t->mHeight, QImage::Format_RGBA8888 );
        for( unsigned int y = 0; y < t->mHeight; ++y ) { for( unsigned int x = 0; x < t->mWidth; ++x ) { const aiTexel& c = t->pcData[ y * t->mWidth + x ]; image.setPixel( x, y, qRgba( c.r, c.g, c.b, c.a ) ); } }
        return image;
    }
    std::string p = path;
    std::replace( p.begin(), p.end(), '\\', '/' ); // some exporters write windows paths
    boost::filesystem::path f( p );
    if( f.is_relative() ) { f = boost::filesystem::path( directory ) / f; }
    QImageReader reader( QString::fromStdString( f.string() ) );
    QImage image = reader.read();
    if( image.isNull() ) { std::cerr << "view-points: failed to read '" << f.string() << "': " << reader.errorString().toStdString() << std::endl; }
    return image;
}

void model::_collect_meshes( const aiNode* node, const aiMatrix4x4& parent )
{
    const aiMatrix4x4& t = parent * node->mTransformation;
    for( unsigned int i = 0; i < node->mNumMeshes; ++i ) { _meshes.push_back( std::make_pair( _scene->mMeshes[ node->mMeshes[i] ], t ) ); }
    for( unsigned int i = 0; i < node->mNumChildren; ++i ) { _collect_meshes( node->mChildren[i], t ); }
}

// material colour, if the model file defines one; assimp adds placeholder materials to models without them:
// named AI_DEFAULT_MATERIAL_NAME (e.g. obj, stl) or unnamed and white (e.g. ply, gltf); treat those as no colour
static boost::optional< QVector4D > material_color( const aiMaterial* material )
{
    if( !material ) { return boost::none; }
    aiString name;
    material->Get( AI_MATKEY_NAME, name );
    aiColor4D c;

    #ifdef AI_MATKEY_BASE_COLOR
    if( material->Get( AI_MATKEY_BASE_COLOR, c ) != AI_SUCCESS && material->Get( AI_MATKEY_COLOR_DIFFUSE, c ) != AI_SUCCESS ) { return boost::none; } // base colour: gltf
    #else
    if( material->Get( AI_MATKEY_COLOR_DIFFUSE, c ) != AI_SUCCESS ) { return boost::none; } // base colour: gltf
    #endif
    if( std::string( name.C_Str() ) == AI_DEFAULT_MATERIAL_NAME ) { return boost::none; }
    if( name.length == 0 && c.r == 1 && c.g == 1 && c.b == 1 && c.a == 1 ) { return boost::none; }
    float opacity;
    if( material->Get( AI_MATKEY_OPACITY, opacity ) == AI_SUCCESS ) { c.a = opacity; } // e.g. obj: d, gltf: base colour alpha
    return QVector4D( c.r, c.g, c.b, c.a );
}

void model::make_meshes( mesh_shader& shader )
{
    COMMA_ASSERT( _scene, "scene is null" );
    std::map< unsigned int, std::shared_ptr< QOpenGLTexture > > textures; // by material index, shared between meshes
    for( const auto& i: _images )
    {
        std::shared_ptr< QOpenGLTexture > t( new QOpenGLTexture( i.second ) ); // generates mipmaps
        t->setMinificationFilter( QOpenGLTexture::LinearMipMapLinear );
        t->setMagnificationFilter( QOpenGLTexture::Linear );
        t->setWrapMode( QOpenGLTexture::Repeat );
        textures[i.first] = t;
    }
    for( const auto& p: _meshes ) // the same mesh may be used by several nodes, e.g. wheels of a vehicle
    {
        const aiMesh* m = p.first;
        const aiMatrix4x4& t = p.second;
        aiMatrix3x3 normal_transform = aiMatrix3x3( t ).Inverse().Transpose();
        unsigned int n; // number of indices per face
        GLenum primitive;
        switch( m->mPrimitiveTypes & ( aiPrimitiveType_POINT | aiPrimitiveType_LINE | aiPrimitiveType_TRIANGLE | aiPrimitiveType_POLYGON ) ) // e.g. obj triangulated quads also have aiPrimitiveType_NGONEncodingFlag set
        {
            case aiPrimitiveType_POINT: n = 1; primitive = GL_POINTS; break;
            case aiPrimitiveType_LINE: n = 2; primitive = GL_LINES; break;
            case aiPrimitiveType_TRIANGLE: n = 3; primitive = GL_TRIANGLES; break;
            default: continue; // polygons should not happen after aiProcess_Triangulate
        }
        auto ti = m->HasTextureCoords( 0 ) ? textures.find( m->mMaterialIndex ) : textures.end();
        std::shared_ptr< QOpenGLTexture > texture = ti == textures.end() ? std::shared_ptr< QOpenGLTexture >() : ti->second;
        const QVector4D& color = material_color( m->mMaterialIndex < _scene->mNumMaterials ? _scene->mMaterials[ m->mMaterialIndex ] : nullptr ).value_or( texture ? QVector4D( 1, 1, 1, 1 ) : mesh_shader::default_color() ); // texture is multiplied by colour
        std::vector< mesh_vertex_t > vertices( m->mNumVertices );
        for( unsigned int j = 0; j < m->mNumVertices; ++j )
        {
            const aiVector3D& v = t * m->mVertices[j];
            vertices[j].position = QVector3D( v.x, v.y, v.z );
            if( m->mNormals ) { aiVector3D w = normal_transform * m->mNormals[j]; w.Normalize(); vertices[j].normal = QVector3D( w.x, w.y, w.z ); }
            if( m->mColors[0] ) { const aiColor4D& c = m->mColors[0][j]; vertices[j].color = QVector4D( c.r, c.g, c.b, c.a ); } // vertex colours, e.g. ply: red, green, blue
            else { vertices[j].color = color; }
            if( texture ) { vertices[j].uv = QVector2D( m->mTextureCoords[0][j].x, m->mTextureCoords[0][j].y ); }
        }
        std::vector< GLuint > indices;
        if( m->mNumFaces == 0 && primitive == GL_POINTS ) // point cloud, e.g. ply without faces
        {
            indices.resize( m->mNumVertices );
            for( unsigned int j = 0; j < m->mNumVertices; ++j ) { indices[j] = j; }
        }
        else
        {
            indices.reserve( m->mNumFaces * n );
            for( unsigned int j = 0; j < m->mNumFaces; ++j )
            {
                const aiFace& f = m->mFaces[j];
                if( f.mNumIndices == n ) { indices.insert( indices.end(), f.mIndices, f.mIndices + n ); }
            }
        }
        shader.meshes.push_back( std::unique_ptr< qopengl::mesh >( new qopengl::mesh ) );
        shader.meshes.back()->update( vertices, indices, primitive, texture );
    }
}

void model::debug()
{
    std::cerr<<"view-points: number of meshes: " << _scene->mNumMeshes << " number of materials: " << _scene->mNumMaterials << " number of textures: " << _scene->mNumTextures << " number of cameras:" << _scene->mNumCameras << std::endl;
    if( !_scene->HasMeshes() ) { std::cerr << "view-points: scene does not have meshes" << std::endl; return; }
    aiMesh* mesh = _scene->mMeshes[0];
    std::cerr << "view-points: first mesh: vertices: " << mesh->mNumVertices << " faces: "<< mesh->mNumFaces << ", material index: " << mesh->mMaterialIndex << " uv[0]: " << mesh->mNumUVComponents[0] << std::endl;
    std::cerr << "view-points: colors: ";
    for( unsigned i = 0; i < AI_MAX_NUMBER_OF_COLOR_SETS; ++i ) { std::cerr << mesh->mColors[i] << ", "; }
    std::cerr << std::endl;
    if( !_scene->HasMaterials() ) { std::cerr << "view-points: scene does not have materials" << std::endl; return; }
    aiMaterial* mat = _scene->mMaterials[mesh->mMaterialIndex];
    std::cerr <<"view-points: material properties: " << mat->mNumProperties << std::endl;
    for( unsigned int i = 0; i < mat->mNumProperties; ++i )
    {
        aiMaterialProperty* prop = mat->mProperties[i];
        std::cerr << "view-points: prop:" << prop->mKey.C_Str() << " " << prop->mDataLength << " ";
        if( prop->mType == aiPTI_String )
        {
            aiString str;
            mat->Get( prop->mKey.C_Str(), 0, 0, str );
            std::cerr << str.C_Str();
        }
        else
        {
            for( unsigned int j = 0; j < prop->mDataLength / 4; ++j )
            {
                switch( prop->mType )
                {
                    case aiPTI_Float: std::cerr << ( j ? "" : "float " ) << ( ( float* )prop->mData)[j] << " "; break;
                    case aiPTI_Integer: std::cerr << ( j ? "" : "int " ) << ( ( int* )prop->mData)[j] << " "; break;
                    default: break;
                }
            }
        }
        std::cerr << std::endl;
    }
}
    
} } } // namespace snark { namespace graphics { namespace qopengl {
    
