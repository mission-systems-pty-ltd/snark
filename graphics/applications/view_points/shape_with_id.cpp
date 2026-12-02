// Copyright (c) 2011 The University of Sydney

/// @author Vsevolod Vlaskine, Cedric Wohlleber

#include <algorithm>
#include <cmath>
#include <sstream>
#include "shape_with_id.h"

namespace snark { namespace graphics { namespace view {

void shape_traits< snark::math::closed_interval< double, 3 > >::update( shape_reader_base& reader, const ShapeWithId< snark::math::closed_interval< double, 3 > >& s, const Eigen::Vector3d& offset )
{
    Eigen::Vector3f min = ( s.shape.min() - offset ).cast< float >();
    Eigen::Vector3f max = ( s.shape.max() - offset ).cast< float >();

    #if Qt3D_VERSION==1
    reader.add_vertex( vertex_t( QVector3D( min.x(), min.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( QVector3D( min.x(), min.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( QVector3D( min.x(), max.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( QVector3D( min.x(), max.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( QVector3D( max.x(), min.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( QVector3D( max.x(), min.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( QVector3D( max.x(), max.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( QVector3D( max.x(), max.y(), min.z() ), s.color ), s.block );
    #else
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), min.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), min.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), min.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), max.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), max.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), max.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), max.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), min.y(), min.z() ), s.color ), s.block );
    
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), min.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), min.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), min.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), max.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), max.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), max.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), max.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), min.y(), max.z() ), s.color ), s.block );
    
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), min.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), min.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), max.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( min.x(), max.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), min.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), min.y(), max.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), max.y(), min.z() ), s.color ), s.block );
    reader.add_vertex( vertex_t( Eigen::Vector3f( max.x(), max.y(), max.z() ), s.color ), s.block );
    #endif

    reader.extent_hull (snark::math::closed_interval< float, 3 >( min, max ) );
}

void shape_traits< std::pair< Eigen::Vector3d, Eigen::Vector3d > >::update( shape_reader_base& reader, const ShapeWithId< std::pair< Eigen::Vector3d, Eigen::Vector3d > >& s, const Eigen::Vector3d& offset )
{
    Eigen::Vector3f first = ( s.shape.first - offset ).cast< float >();
    Eigen::Vector3f second = ( s.shape.second - offset ).cast< float >();
    //if(    comma::math::equal( first.x(), second.x() )
    //    && comma::math::equal( first.y(), second.y() )
    //    && comma::math::equal( first.z(), second.z() ) ) { return; } // todo: draw a point instead?
    reader.add_vertex( vertex_t( first, s.color ), s.block );
    reader.add_vertex( vertex_t( second, s.color ), s.block );
    reader.extent_hull(first);
    reader.extent_hull(second);
}

void shape_traits< axis >::update( shape_reader_base& reader, const ShapeWithId< axis >& s, const Eigen::Vector3d& offset )
{
    color_t color = s.color;
    const Eigen::Vector3d& pos = s.shape.position - offset;
    const Eigen::Matrix3d& ori = rotation_matrix::rotation( s.shape.orientation );
    Eigen::Vector3d una{ reader.length, 0, 0 };
    Eigen::Vector3d p = pos + ori * una;
    if( !reader.has_color ) { color = COLOR_RED; }
    reader.add_vertex( vertex_t( pos, color ), s.block );
    reader.add_vertex( vertex_t( p, color ), s.block );
    // todo! there is inconsistency in how labels are treated for axis shape and other shapes:
    //       for other shapes, label offset is subtracted in shape reader, thus here as a
    //       workaround, axis labels have no offset appied while the axis vertices do
    //       have offset applied, hence label_t( p + offset, ... ); this is inconsistent
    //       and error-prone; make it more consistent: apply offset to everything at one place
    reader.add_label( label_t( p + offset, color, reader.axis_labels()[0] ), s.block );
    Eigen::Matrix3d y_r = rotation_matrix::rotation( Eigen::Vector3d( 0, 0, M_PI/2 ) );
    p = pos + ori * y_r * una;
    if( !reader.has_color ) { color = COLOR_GREEN; }
    reader.add_vertex( vertex_t( pos, color ), s.block );
    reader.add_vertex( vertex_t( p, color ), s.block );
    reader.add_label( label_t( p + offset, color, reader.axis_labels()[1] ), s.block );
    Eigen::Matrix3d z_r = rotation_matrix::rotation( Eigen::Vector3d( 0, -M_PI / 2, 0 ) );
    p = pos + ori * z_r * una;
    if( !reader.has_color ) { color = COLOR_BLUE; }
    reader.add_vertex( vertex_t( pos, color ), s.block );
    reader.add_vertex( vertex_t( p, color ), s.block );
    reader.add_label( label_t( p + offset, color, reader.axis_labels()[2] ), s.block );
    reader.extent_hull( pos.cast< float >() );
    reader.extent_hull( p.cast< float >() );
}

static std::vector< double > multiples( double min, double max, double resolution ) // multiples of resolution in [min,max]
{
    std::vector< double > v;
    for( double k = std::ceil( min / resolution - 1e-9 ); k * resolution <= max + resolution * 1e-9; k += 1 ) { v.push_back( k * resolution ); }
    return v;
}

std::vector< double > grid::lines( unsigned int i ) const
{
    std::vector< double > v{ min[i] };
    for( double x: multiples( min[i], max[i], resolution ) ) { if( x > v.back() + resolution * 1e-9 ) { v.push_back( x ); } }
    if( max[i] > v.back() + resolution * 1e-9 ) { v.push_back( max[i] ); }
    return v;
}

std::vector< double > grid::notches() const
{
    std::vector< double > v;
    for( double z: multiples( min.z(), max.z(), resolution ) ) { if( std::abs( z ) > resolution * 1e-9 ) { v.push_back( z ); } }
    return v;
}

std::vector< double > grid::labelled( unsigned int i ) const
{
    const std::vector< double >& m = multiples( min[i], max[i], resolution );
    const long step = std::max( 1L, long( std::ceil( m.size() / 20. ) ) ); // label every step-th multiple, if too many
    std::vector< double > v;
    for( double x: m ) { long k = std::lround( x / resolution ); if( k != 0 && k % step == 0 ) { v.push_back( x ); } }
    return v;
}

void shape_traits< grid >::update( shape_reader_base& reader, const ShapeWithId< grid >& s, const Eigen::Vector3d& offset )
{
    const grid& g = s.shape;
    const Eigen::Vector3d& pos = g.position - offset;
    const Eigen::Matrix3d& r = rotation_matrix::rotation( g.orientation );
    auto line = [&]( const Eigen::Vector3d& a, const Eigen::Vector3d& b )
    {
        const Eigen::Vector3d& p = pos + r * a;
        const Eigen::Vector3d& q = pos + r * b;
        reader.add_vertex( vertex_t( p, s.color ), s.block );
        reader.add_vertex( vertex_t( q, s.color ), s.block );
        reader.extent_hull( p.cast< float >() );
        reader.extent_hull( q.cast< float >() );
    };
    auto label = [&]( const Eigen::Vector3d& a, const std::string& text, unsigned int font_size ) { reader.add_label( label_t( pos + r * a + offset, s.color, text, font_size ), s.block ); }; // label offset is subtracted later, see shape_traits< axis >::update()
    auto text = []( double x ) { std::ostringstream oss; oss << x; return oss.str(); };
    const unsigned int letter_font_size = std::max( 8u, reader.font_size * 4 / 5 );
    const unsigned int number_font_size = std::max( 8u, reader.font_size * 2 / 3 );
    const double h = g.resolution * 0.1; // notch half-length
    const double margin = g.resolution * 0.6; // axis letters beyond axis ends, clear of the last coordinate label
    for( double x: g.lines( 0 ) ) { line( Eigen::Vector3d( x, g.min.y(), 0 ), Eigen::Vector3d( x, g.max.y(), 0 ) ); }
    for( double y: g.lines( 1 ) ) { line( Eigen::Vector3d( g.min.x(), y, 0 ), Eigen::Vector3d( g.max.x(), y, 0 ) ); }
    const double x0 = std::max( g.min.x(), std::min( 0., g.max.x() ) ); // x and y axes: through origin or, if origin outside of grid, along nearest edge
    const double y0 = std::max( g.min.y(), std::min( 0., g.max.y() ) );
    label( Eigen::Vector3d( g.max.x() + margin, y0, 0 ), "x", letter_font_size );
    label( Eigen::Vector3d( x0, g.max.y() + margin, 0 ), "y", letter_font_size );
    for( double x: g.labelled( 0 ) ) { label( Eigen::Vector3d( x, y0 + h, 0 ), text( x ), number_font_size ); }
    for( double y: g.labelled( 1 ) ) { label( Eigen::Vector3d( x0 + h, y, 0 ), text( y ), number_font_size ); }
    if( !g.axis ) { return; }
    const double top = g.min.z() < 0 ? g.min.z() - 2 * h : g.min.z(); // extend axis beyond last notch, unless the end is at the grid plane
    const double bottom = g.max.z() > 0 ? g.max.z() + 2 * h : g.max.z();
    line( Eigen::Vector3d( 0, 0, top ), Eigen::Vector3d( 0, 0, bottom ) );
    for( double z: g.notches() )
    {
        line( Eigen::Vector3d( -h, 0, z ), Eigen::Vector3d( h, 0, z ) );
        line( Eigen::Vector3d( 0, -h, z ), Eigen::Vector3d( 0, h, z ) );
    }
    for( double z: g.labelled( 2 ) ) { label( Eigen::Vector3d( h, h, z ), text( z ), number_font_size ); }
    label( Eigen::Vector3d( 0, 0, top - margin ), "z", letter_font_size ); // at the top, i.e. towards negative z
}

} } } // namespace snark { namespace graphics { namespace view {
