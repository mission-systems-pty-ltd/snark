import pytest
from check import check, names

@pytest.mark.parametrize( 'name', names( 'csv-table' ) )
def test_case( name, browser, site, backend ): check( name, browser, site, backend )
