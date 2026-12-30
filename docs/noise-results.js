// 由 tools/check_lab_noise.cjs 生成的四组教学仿真，每组 64 例。
window.NoiseResults = {
  "groups": [
    {
      "id": "quiet",
      "name": "关闭噪声",
      "n": 64,
      "common": 64,
      "commonFull": 64,
      "pid": {
        "n": 64,
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "full": 64,
        "position_cm": 11.029404002273619,
        "angle_deg": 2.131851958747902,
        "settle_s": 2.0749999999999997,
        "energy": 12.39578691114129,
        "delta_n": 0.7471159952234462,
        "peak_n": 8.16937263064655,
        "tailDelta": 0.00019328969383197793,
        "tailVelocity": 0.10754724281447815,
        "tailPosition": 0.06216339334475645,
        "tailAngle": 0.010937204642924943,
        "exceeded": {
          "x": 0,
          "v": 0,
          "theta": 0,
          "omega": 0
        }
      },
      "lqr": {
        "n": 64,
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "full": 64,
        "position_cm": 10.44363649244198,
        "angle_deg": 2.1331013635491134,
        "settle_s": 1.9916666666666663,
        "energy": 13.627160183981692,
        "delta_n": 0.7445071210957237,
        "peak_n": 8.402246292383346,
        "tailDelta": 0.00018402050471075278,
        "tailVelocity": 0.049852655094123226,
        "tailPosition": 0.011947187673411214,
        "tailAngle": 0.007561400741372708,
        "exceeded": {
          "x": 0,
          "v": 0,
          "theta": 0,
          "omega": 0
        }
      },
      "mpc": {
        "n": 64,
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "full": 64,
        "position_cm": 12.145871020135388,
        "angle_deg": 2.2905947757570666,
        "settle_s": 2.225000000000001,
        "energy": 10.801656075781512,
        "delta_n": 0.5121011185228596,
        "peak_n": 6.4928695608625135,
        "tailDelta": 0.0001727679603383889,
        "tailVelocity": 0.124505665461402,
        "tailPosition": 0.048861998732967926,
        "tailAngle": 0.01073965738673315,
        "exceeded": {
          "x": 0,
          "v": 0,
          "theta": 0,
          "omega": 0
        }
      }
    },
    {
      "id": "sensor",
      "name": "仅传感器",
      "n": 64,
      "common": 32,
      "commonFull": 64,
      "pid": {
        "n": 64,
        "success": 37,
        "failed": 0,
        "timeout": 27,
        "full": 64,
        "position_cm": 10.37316337856105,
        "angle_deg": 2.033387640806938,
        "settle_s": 4.60625,
        "energy": 12.401340701858246,
        "delta_n": 0.9397977685172618,
        "peak_n": 8.03384173962083,
        "tailDelta": 0.5689064683760843,
        "tailVelocity": 2.97949895853839,
        "tailPosition": 0.8105529162580323,
        "tailAngle": 0.2454101228737584,
        "exceeded": {
          "x": 5,
          "v": 25,
          "theta": 0,
          "omega": 5
        }
      },
      "lqr": {
        "n": 64,
        "success": 35,
        "failed": 0,
        "timeout": 29,
        "full": 64,
        "position_cm": 9.876770395386078,
        "angle_deg": 2.0313852037825,
        "settle_s": 4.668750000000001,
        "energy": 13.653194665147534,
        "delta_n": 0.990069470965263,
        "peak_n": 8.278921064899592,
        "tailDelta": 0.6478132452042786,
        "tailVelocity": 3.089783649761722,
        "tailPosition": 0.7917110758293976,
        "tailAngle": 0.2457874689240694,
        "exceeded": {
          "x": 5,
          "v": 27,
          "theta": 0,
          "omega": 6
        }
      },
      "mpc": {
        "n": 64,
        "success": 41,
        "failed": 0,
        "timeout": 23,
        "full": 64,
        "position_cm": 11.59841399788623,
        "angle_deg": 2.2032551236429905,
        "settle_s": 4.495833333333334,
        "energy": 10.292001822897726,
        "delta_n": 0.5984482926398427,
        "peak_n": 6.188106040511975,
        "tailDelta": 0.32070641772965003,
        "tailVelocity": 2.793001150682804,
        "tailPosition": 0.9402971901776831,
        "tailAngle": 0.2520845373847936,
        "exceeded": {
          "x": 7,
          "v": 19,
          "theta": 0,
          "omega": 1
        }
      }
    },
    {
      "id": "motor",
      "name": "仅电机",
      "n": 64,
      "common": 52,
      "commonFull": 64,
      "pid": {
        "n": 64,
        "success": 62,
        "failed": 0,
        "timeout": 2,
        "full": 64,
        "position_cm": 11.210667987319036,
        "angle_deg": 2.166380420589036,
        "settle_s": 2.302564102564103,
        "energy": 12.903389948217713,
        "delta_n": 0.8277008453845661,
        "peak_n": 8.176003781482063,
        "tailDelta": 0.3260497403575156,
        "tailVelocity": 1.6763379625768018,
        "tailPosition": 0.4566761242791697,
        "tailAngle": 0.13514021995061107,
        "exceeded": {
          "x": 0,
          "v": 2,
          "theta": 0,
          "omega": 0
        }
      },
      "lqr": {
        "n": 64,
        "success": 63,
        "failed": 0,
        "timeout": 1,
        "full": 64,
        "position_cm": 10.601308314248778,
        "angle_deg": 2.168441845036942,
        "settle_s": 2.148717948717949,
        "energy": 14.207977810363168,
        "delta_n": 0.8276852073278822,
        "peak_n": 8.396082187079477,
        "tailDelta": 0.3380203450342384,
        "tailVelocity": 1.5872362907874016,
        "tailPosition": 0.40231551615966504,
        "tailAngle": 0.12343113001595511,
        "exceeded": {
          "x": 0,
          "v": 1,
          "theta": 0,
          "omega": 0
        }
      },
      "mpc": {
        "n": 64,
        "success": 52,
        "failed": 0,
        "timeout": 12,
        "full": 64,
        "position_cm": 12.331407416335422,
        "angle_deg": 2.330144679818172,
        "settle_s": 3.5820512820512835,
        "energy": 11.328987063846785,
        "delta_n": 0.5968039917089881,
        "peak_n": 6.542706118729729,
        "tailDelta": 0.2753849771421373,
        "tailVelocity": 2.3208296543886964,
        "tailPosition": 0.7817945954285832,
        "tailAngle": 0.20572995610548184,
        "exceeded": {
          "x": 2,
          "v": 10,
          "theta": 0,
          "omega": 0
        }
      }
    },
    {
      "id": "both",
      "name": "两者叠加",
      "n": 64,
      "common": 13,
      "commonFull": 64,
      "pid": {
        "n": 64,
        "success": 21,
        "failed": 0,
        "timeout": 43,
        "full": 64,
        "position_cm": 11.680387421089144,
        "angle_deg": 2.2065219993141576,
        "settle_s": 4.912820512820511,
        "energy": 13.893210684685917,
        "delta_n": 1.0348731675402407,
        "peak_n": 7.819140508494569,
        "tailDelta": 0.6606735124744546,
        "tailVelocity": 3.415008481613265,
        "tailPosition": 0.8898732841923869,
        "tailAngle": 0.277528813672727,
        "exceeded": {
          "x": 7,
          "v": 42,
          "theta": 1,
          "omega": 9
        }
      },
      "lqr": {
        "n": 64,
        "success": 22,
        "failed": 0,
        "timeout": 42,
        "full": 64,
        "position_cm": 10.844274986030372,
        "angle_deg": 2.217560589237064,
        "settle_s": 4.912820512820511,
        "energy": 15.87504095118641,
        "delta_n": 1.0585360173536549,
        "peak_n": 8.06133449760653,
        "tailDelta": 0.7364594566296704,
        "tailVelocity": 3.469202154716441,
        "tailPosition": 0.8514447611228628,
        "tailAngle": 0.2727198901406967,
        "exceeded": {
          "x": 7,
          "v": 41,
          "theta": 1,
          "omega": 13
        }
      },
      "mpc": {
        "n": 64,
        "success": 18,
        "failed": 0,
        "timeout": 46,
        "full": 64,
        "position_cm": 12.478614405040453,
        "angle_deg": 2.34866646344502,
        "settle_s": 4.871794871794872,
        "energy": 12.318354394754495,
        "delta_n": 0.6840401812317012,
        "peak_n": 6.462371142384707,
        "tailDelta": 0.42455629074498513,
        "tailVelocity": 3.624642870258395,
        "tailPosition": 1.1613970703747074,
        "tailAngle": 0.32175064938814835,
        "exceeded": {
          "x": 17,
          "v": 40,
          "theta": 1,
          "omega": 5
        }
      }
    }
  ]
};
