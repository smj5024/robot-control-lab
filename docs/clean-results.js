// 由 tools.export_clean 从无噪声配对复验生成。
window.CleanResults = {
  "protocol": "cart-clean-v1",
  "mpc": {
    "horizon": 12,
    "q": [
      145,
      4,
      590,
      0.1
    ],
    "r": 1.0,
    "slew_cost": 1.5
  },
  "groups": [
    {
      "id": "all",
      "name": "全部工况",
      "n": 640,
      "common": 546,
      "pid": {
        "success": 566,
        "failed": 74,
        "timeout": 0,
        "error": 0,
        "n": 640,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 10.405963935123577,
        "angle_deg": 1.9021575972724716,
        "settle_s": 2.2781440781440785,
        "delta_n": 0.6401171360459743,
        "energy": 8.945614320449208,
        "peak_n": 6.823583974572441
      },
      "lqr": {
        "success": 558,
        "failed": 82,
        "timeout": 0,
        "error": 0,
        "n": 640,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 9.93745712024837,
        "angle_deg": 1.911768378220575,
        "settle_s": 2.1987789987789985,
        "delta_n": 0.6850968466625383,
        "energy": 9.856802830238738,
        "peak_n": 7.216206169007984
      },
      "mpc": {
        "success": 608,
        "failed": 32,
        "timeout": 0,
        "error": 0,
        "n": 640,
        "constrained": 816,
        "fallbacks": 0,
        "position_cm": 11.64942789250859,
        "angle_deg": 2.0291201021514236,
        "settle_s": 2.448595848595849,
        "delta_n": 0.4319985547011316,
        "energy": 7.583782159517544,
        "peak_n": 4.950800570779133
      },
      "vs_pid": {
        "won": 54,
        "lost": 12,
        "ci_pp": [
          4.062500000000001,
          8.75
        ]
      },
      "vs_lqr": {
        "won": 62,
        "lost": 12,
        "ci_pp": [
          5.9375,
          9.6875
        ]
      }
    },
    {
      "id": "angle",
      "name": "初始摆角",
      "n": 64,
      "common": 64,
      "pid": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 9.516854617514774,
        "angle_deg": 1.8798979244386504,
        "settle_s": 2.0104166666666665,
        "delta_n": 0.6732538707502789,
        "energy": 10.52037378120396,
        "peak_n": 7.8542680040788575
      },
      "lqr": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 9.20070085037354,
        "angle_deg": 1.8706056779871556,
        "settle_s": 1.9416666666666667,
        "delta_n": 0.6994615895260218,
        "energy": 11.212983489439651,
        "peak_n": 8.095283743025181
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 10.90605391583638,
        "angle_deg": 2.0548073800253412,
        "settle_s": 2.189583333333333,
        "delta_n": 0.4637724623074126,
        "energy": 8.730436024466226,
        "peak_n": 5.975758276860911
      },
      "vs_pid": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      },
      "vs_lqr": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      }
    },
    {
      "id": "position",
      "name": "初始车位",
      "n": 64,
      "common": 64,
      "pid": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 13.5554980529132,
        "angle_deg": 1.1679484913801441,
        "settle_s": 1.9479166666666667,
        "delta_n": 0.3263965011786557,
        "energy": 1.9282501033237964,
        "peak_n": 2.832728074631286
      },
      "lqr": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 13.405665505923025,
        "angle_deg": 1.2119710577603255,
        "settle_s": 1.9041666666666668,
        "delta_n": 0.38594469906257817,
        "energy": 2.281797463362241,
        "peak_n": 3.2713984778384813
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 14.098484886256923,
        "angle_deg": 1.0592622855333085,
        "settle_s": 2.0479166666666666,
        "delta_n": 0.1816546874337816,
        "energy": 1.1228507124302811,
        "peak_n": 1.5683004453427702
      },
      "vs_pid": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      },
      "vs_lqr": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      }
    },
    {
      "id": "velocity",
      "name": "初始车速",
      "n": 64,
      "common": 64,
      "pid": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 13.04503024757261,
        "angle_deg": 2.63910747969549,
        "settle_s": 2.189583333333333,
        "delta_n": 0.6648905537683846,
        "energy": 7.4916745891962675,
        "peak_n": 5.79821374097632
      },
      "lqr": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 12.088010167240054,
        "angle_deg": 2.7068957964611053,
        "settle_s": 2.0500000000000003,
        "delta_n": 0.731268382741855,
        "energy": 9.446135249317162,
        "peak_n": 6.547950529336487
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 14.016599694321584,
        "angle_deg": 2.6431658065058823,
        "settle_s": 2.28125,
        "delta_n": 0.3893864518464353,
        "energy": 6.007613495670411,
        "peak_n": 3.58398766370221
      },
      "vs_pid": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      },
      "vs_lqr": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      }
    },
    {
      "id": "spin",
      "name": "初始角速度",
      "n": 64,
      "common": 64,
      "pid": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 15.282001066291484,
        "angle_deg": 2.710402045757744,
        "settle_s": 2.3270833333333334,
        "delta_n": 0.8943616618621137,
        "energy": 16.392103684474545,
        "peak_n": 9.18158962581202
      },
      "lqr": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 13.72489337454761,
        "angle_deg": 2.7994910650835862,
        "settle_s": 2.1645833333333333,
        "delta_n": 0.883150814762315,
        "energy": 19.37405097244401,
        "peak_n": 9.457969841404966
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 32,
        "fallbacks": 0,
        "position_cm": 15.729539782581162,
        "angle_deg": 2.796046161823493,
        "settle_s": 2.3833333333333333,
        "delta_n": 0.625152364441955,
        "energy": 15.565492127798834,
        "peak_n": 7.808404153725453
      },
      "vs_pid": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      },
      "vs_lqr": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      }
    },
    {
      "id": "mass",
      "name": "小车质量",
      "n": 64,
      "common": 64,
      "pid": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 7.689284932817751,
        "angle_deg": 1.5587237799146993,
        "settle_s": 1.90625,
        "delta_n": 0.6327067606990646,
        "energy": 7.538548540527564,
        "peak_n": 7.737409411450413
      },
      "lqr": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 7.473460986779746,
        "angle_deg": 1.5205090199707108,
        "settle_s": 1.8666666666666667,
        "delta_n": 0.7013267454196764,
        "energy": 7.95033293975672,
        "peak_n": 8.275730584460657
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 9.344532250281011,
        "angle_deg": 1.7890383542353812,
        "settle_s": 2.1354166666666665,
        "delta_n": 0.4054581876068761,
        "energy": 5.934867924369436,
        "peak_n": 5.122436276059463
      },
      "vs_pid": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      },
      "vs_lqr": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      }
    },
    {
      "id": "length",
      "name": "摆杆长度",
      "n": 64,
      "common": 64,
      "pid": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 7.9567372483558225,
        "angle_deg": 1.6823565456179328,
        "settle_s": 2.060416666666667,
        "delta_n": 0.6763240878602239,
        "energy": 8.958492620540795,
        "peak_n": 7.946856518360285
      },
      "lqr": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 7.7546900587661804,
        "angle_deg": 1.6457983360115767,
        "settle_s": 1.9854166666666668,
        "delta_n": 0.7426266188924128,
        "energy": 9.407688321101745,
        "peak_n": 8.420390146658647
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 9.621819729479435,
        "angle_deg": 1.8989276959324257,
        "settle_s": 2.2895833333333333,
        "delta_n": 0.4289201295073973,
        "energy": 6.818114456830024,
        "peak_n": 5.295160296613224
      },
      "vs_pid": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      },
      "vs_lqr": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      }
    },
    {
      "id": "pulse",
      "name": "外力冲击",
      "n": 64,
      "common": 64,
      "pid": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 8.912319834910896,
        "angle_deg": 1.9080528292890846,
        "settle_s": 3.9125,
        "delta_n": 0.7842726467112955,
        "energy": 13.06111540500462,
        "peak_n": 8.031396262333546,
        "recovered": 64,
        "recovery_s": 2.1125000000000003
      },
      "lqr": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 8.571554073059737,
        "angle_deg": 1.83979120521713,
        "settle_s": 3.8291666666666666,
        "delta_n": 0.8354718148348538,
        "energy": 13.243575145632285,
        "peak_n": 8.399502267173148,
        "recovered": 64,
        "recovery_s": 2.029166666666667
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 11.14826565722358,
        "angle_deg": 2.2534288783778527,
        "settle_s": 4.195833333333334,
        "delta_n": 0.6090103877274875,
        "energy": 12.02980330759521,
        "peak_n": 5.8543161793082055,
        "recovered": 64,
        "recovery_s": 2.3958333333333335
      },
      "vs_pid": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      },
      "vs_lqr": {
        "won": 0,
        "lost": 0,
        "ci_pp": [
          0.0,
          0.0
        ]
      }
    },
    {
      "id": "force",
      "name": "推力受限",
      "n": 64,
      "common": 60,
      "pid": {
        "success": 62,
        "failed": 2,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 9.246105556581153,
        "angle_deg": 1.9387224198752009,
        "settle_s": 2.068888888888889,
        "delta_n": 0.501732997963242,
        "energy": 7.1408290829745145,
        "peak_n": 4.999676838521645
      },
      "lqr": {
        "success": 60,
        "failed": 4,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 9.081987905773742,
        "angle_deg": 1.9894598655361746,
        "settle_s": 2.035555555555556,
        "delta_n": 0.5290332697187463,
        "energy": 7.722029167834061,
        "peak_n": 5.04120570149877
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 146,
        "fallbacks": 0,
        "position_cm": 10.145325010950314,
        "angle_deg": 1.966248059550593,
        "settle_s": 2.2311111111111113,
        "delta_n": 0.3849481581490207,
        "energy": 5.9905076064178635,
        "peak_n": 4.480838187225569
      },
      "vs_pid": {
        "won": 2,
        "lost": 0,
        "ci_pp": [
          0.0,
          9.375
        ]
      },
      "vs_lqr": {
        "won": 4,
        "lost": 0,
        "ci_pp": [
          0.0,
          15.625
        ]
      }
    },
    {
      "id": "slew",
      "name": "力差受限",
      "n": 64,
      "common": 6,
      "pid": {
        "success": 12,
        "failed": 52,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 6.113084399381009,
        "angle_deg": 1.4309454183072325,
        "settle_s": 1.9111111111111112,
        "delta_n": 0.4925181981853224,
        "energy": 4.417756413046905,
        "peak_n": 4.753832929121706
      },
      "lqr": {
        "success": 6,
        "failed": 58,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 5.917387838246537,
        "angle_deg": 1.440741156029583,
        "settle_s": 1.8222222222222222,
        "delta_n": 0.5272528313103999,
        "energy": 4.778537903769736,
        "peak_n": 4.840772911188405
      },
      "mpc": {
        "success": 64,
        "failed": 0,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 420,
        "fallbacks": 0,
        "position_cm": 7.075781008675105,
        "angle_deg": 1.4702030076381458,
        "settle_s": 2.111111111111111,
        "delta_n": 0.34109601723022537,
        "energy": 3.2870345576329165,
        "peak_n": 3.8374119650496454
      },
      "vs_pid": {
        "won": 52,
        "lost": 0,
        "ci_pp": [
          65.625,
          93.75
        ]
      },
      "vs_lqr": {
        "won": 58,
        "lost": 0,
        "ci_pp": [
          78.125,
          100.0
        ]
      }
    },
    {
      "id": "rail",
      "name": "窄轨",
      "n": 64,
      "common": 32,
      "pid": {
        "success": 44,
        "failed": 20,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 7.153656398819361,
        "angle_deg": 1.4591790080754474,
        "settle_s": 1.925,
        "delta_n": 0.5844899347835767,
        "energy": 6.636043036098026,
        "peak_n": 7.396740544418403
      },
      "lqr": {
        "success": 44,
        "failed": 20,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 0,
        "fallbacks": 0,
        "position_cm": 6.981674537861033,
        "angle_deg": 1.4290474217695104,
        "settle_s": 1.875,
        "delta_n": 0.6401663291067856,
        "energy": 6.973790582195165,
        "peak_n": 7.830160967745565
      },
      "mpc": {
        "success": 32,
        "failed": 32,
        "timeout": 0,
        "error": 0,
        "n": 64,
        "constrained": 218,
        "fallbacks": 0,
        "position_cm": 8.688578249309261,
        "angle_deg": 1.670130442501779,
        "settle_s": 2.154166666666667,
        "delta_n": 0.3785326980852857,
        "energy": 5.131406256857587,
        "peak_n": 4.935221811199743
      },
      "vs_pid": {
        "won": 0,
        "lost": 12,
        "ci_pp": [
          -34.375,
          -6.25
        ]
      },
      "vs_lqr": {
        "won": 0,
        "lost": 12,
        "ci_pp": [
          -34.375,
          -6.25
        ]
      }
    }
  ]
};
