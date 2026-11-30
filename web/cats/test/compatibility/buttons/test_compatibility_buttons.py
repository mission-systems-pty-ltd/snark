import pytest
from check import check, names

@pytest.mark.parametrize( 'name', names( 'buttons' ) )
def test_case( name, browser, site, backend ): check( name, browser, site, backend )
