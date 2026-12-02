// Copyright (c) 2017 The University of Sydney

/// @author Navid Pirmarzdashti

#pragma once

#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include <map>
#include <utility>
#include <QImage>
#include <vector>
#include "../../../math/interval.h"
#include "mesh_shader.h"

namespace snark { namespace graphics { namespace qopengl {

/// import model files using ASSIMP library
/// creates and adds meshes to a mesh_shader
/// the mesh_shader then does the rendering, so all paint related code should be in mesh_shader and mesh classes
/// options: 
///     hold an array of shared ptr to meshes in case they need updating -> this is better for future animation
///     clear shader mesh array and add new ones every time we load model
class model
{
public:
    model();

    /// load model from file
    void load( const std::string& file_name );
    
    /// creates meshes from model and adds them to shader; gl context should be current
    void make_meshes( mesh_shader& shader );

    /// bounding box of all vertices in model coordinates
    const snark::math::closed_interval< float, 3 >& extents() const { return _extents; }

    void debug();

protected:
    Assimp::Importer _importer;
    const aiScene* _scene;
    snark::math::closed_interval< float, 3 > _extents;
    std::vector< std::pair< const aiMesh*, aiMatrix4x4 > > _meshes; // meshes with their node transforms, i.e. model coordinates
    std::map< unsigned int, QImage > _images; // diffuse textures by material index, loaded with the model, i.e. no gl context needed
    void _collect_meshes( const aiNode* node, const aiMatrix4x4& parent );
    QImage _load_image( const std::string& path, const std::string& directory ) const;
};
    
} } } // namespace snark { namespace graphics { namespace qopengl {
