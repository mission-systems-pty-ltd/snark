// feed type -> class
import { text_feed } from './text.js';
import { csv_feed } from './csv.js';
import { graph_feed } from './graph.js';
import { start_stop_feed } from './start_stop.js';
import { image_feed } from './image.js';
import { stream_feed } from './stream.js';
import { track_feed } from './track.js';
import { map_feed } from './map.js';

export const classes = { 'text': text_feed, 'csv': csv_feed, 'csv-table': csv_feed, 'graph': graph_feed, 'start_stop': start_stop_feed, 'image': image_feed, 'stream': stream_feed, 'track': track_feed, 'map': map_feed };
