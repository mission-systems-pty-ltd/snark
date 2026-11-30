IF( snark_build_web_feeds )
	ADD_SUBDIRECTORY( feeds )
ENDIF( snark_build_web_feeds )

OPTION( snark_build_web_cats "snark: install cats, web feeds frontend in plain javascript" OFF )
IF( snark_build_web_cats )
	ADD_SUBDIRECTORY( cats )
ENDIF( snark_build_web_cats )
