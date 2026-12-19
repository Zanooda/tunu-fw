from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class TunuInputCeilingTests(unittest.TestCase):
    def test_input_ceiling_and_unchanged_defaults_and_protections(self):
        source = r'''
#include <assert.h>
#include "hw_harry_UNU.h"
int main(void) {
    const float input[] = {HW_LIM_CURRENT_IN};
    const float phase[] = {HW_LIM_CURRENT};
    const float absolute[] = {HW_LIM_CURRENT_ABS};
    const float voltage[] = {HW_LIM_VIN};
    const float temperature[] = {HW_LIM_TEMP_FET};
    const float duty[] = {HW_LIM_DUTY_MAX};
    assert(input[0] == -500.0f && input[1] == 500.0f);
    assert(phase[0] == -600.0f && phase[1] == 600.0f);
    assert(absolute[0] == 0.0f && absolute[1] == 700.0f);
    assert(voltage[0] == 7.0f && voltage[1] == 75.0f);
    assert(temperature[0] == -40.0f && temperature[1] == 110.0f);
    assert(duty[0] == 0.0f && duty[1] == 0.95f);
    assert(MCCONF_L_IN_CURRENT_MAX == 50.0f);
    assert(MCCONF_L_IN_CURRENT_MIN == -50.0f);
    assert(MCCONF_L_MAX_ABS_CURRENT == 150.0f);
    assert(MCCONF_L_MIN_VOLTAGE == 20.0f && MCCONF_L_MAX_VOLTAGE == 65.0f);
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as directory:
            program = Path(directory) / 'limits.c'
            executable = Path(directory) / 'limits'
            program.write_text(source)
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                            '-I', str(ROOT / 'hwconf/harrydrive'), str(program),
                            '-o', str(executable)], check=True, capture_output=True, text=True)
            subprocess.run([str(executable)], check=True, capture_output=True, text=True)

    def test_native_setter_still_applies_hardware_limits(self):
        source = (ROOT / 'lispBM/lispif_c_lib.c').read_text()
        function = source.split('static bool lib_set_cfg_float(', 1)[1].split('static bool lib_set_cfg_int(', 1)[0]
        self.assertRegex(function, r'case CFG_PARAM_l_in_current_max:\s*mcconf->l_in_current_max = value;\s*changed_mc = 1;')
        self.assertIn('commands_apply_mcconf_hw_limits(mcconf);', function)

    def test_limit_application_uses_the_board_input_range(self):
        source = (ROOT / 'comm/commands.c').read_text()
        self.assertRegex(source, re.compile(r'#ifdef HW_LIM_CURRENT_IN\s+'
                                           r'utils_truncate_number\(&mcconf->l_in_current_max, HW_LIM_CURRENT_IN\);\s+'
                                           r'utils_truncate_number\(&mcconf->l_in_current_min, HW_LIM_CURRENT_IN\);'))


if __name__ == '__main__':
    unittest.main()
