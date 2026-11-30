# same variable and default as in web/feeds: cats.html lives next to the pages it replaces and shares their config directory
SET( snark_web_feeds_dir "/var/www/html/feeds" CACHE STRING "web server directory to install snark web feeds frontend" )
INSTALL( DIRECTORY frontend/ DESTINATION ${snark_web_feeds_dir} USE_SOURCE_PERMISSIONS )
INSTALL( CODE "EXECUTE_PROCESS( COMMAND mkdir -p ${snark_web_feeds_dir}/config )" )
