// Copyright (c) 2026 Vsevolod Vlaskine

#pragma once

#include <cstddef>
#include <unordered_map>
#include <vector>
#include <comma/base/types.h>
#include "../../block_buffer.h"

namespace snark { namespace graphics { namespace view {

/// values from a circular buffer rearranged as contiguous groups with the same id, e.g. to draw a separate line strip or loop for each id
///
/// - groups are ordered by the first appearance of their ids
/// - inside of a group, values are ordered from the oldest to the latest
template < typename T >
class grouping
{
    public:
        /// values and ids are expected to be filled in lockstep
        void update( const block_buffer< T >& values, const block_buffer< comma::uint32 >& ids );

        /// values, contiguous for each group
        const std::vector< T >& values() const { return _values; }

        /// number of values in each group
        const std::vector< std::size_t >& sizes() const { return _sizes; }

    private:
        std::vector< T > _values;
        std::vector< std::size_t > _sizes;
        std::vector< std::size_t > _offsets;
        std::vector< std::size_t > _groups;
        std::unordered_map< comma::uint32, std::size_t > _indices;
};

template < typename T >
inline void grouping< T >::update( const block_buffer< T >& values, const block_buffer< comma::uint32 >& ids )
{
    const std::size_t size = values.size();
    const std::size_t begin = values.begin();
    const std::size_t capacity = values.values().size();
    _indices.clear();
    _sizes.clear();
    _groups.resize( size );
    for( std::size_t i = 0; i < size; ++i )
    {
        const auto& r = _indices.emplace( ids.values()[ ( begin + i ) % capacity ], _sizes.size() );
        if( r.second ) { _sizes.push_back( 0 ); }
        _groups[i] = r.first->second;
        ++_sizes[ _groups[i] ];
    }
    _offsets.resize( _sizes.size() );
    for( std::size_t i = 0, offset = 0; i < _sizes.size(); offset += _sizes[i], ++i ) { _offsets[i] = offset; }
    _values.resize( size );
    for( std::size_t i = 0; i < size; ++i ) { _values[ _offsets[ _groups[i] ]++ ] = values.values()[ ( begin + i ) % capacity ]; }
}

} } } // namespace snark { namespace graphics { namespace view {
