"""按清单读取固定版本的 MuJoCo Menagerie 物理模型和授权文件。"""

from __future__ import annotations

import hashlib
import urllib.request
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import NamedTemporaryFile

import mujoco as mj

from ._assets import FILES, REVISION

BASE_URL = (
    f"https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/{REVISION}/"
)

SOURCES = {
    "cf2": "bitcraze_crazyflie_2/cf2.xml",
    "go1": "unitree_go1/go1.xml",
    "g1": "unitree_g1/g1.xml",
}


def _verify(name: str, body: bytes) -> bytes:
    """校验 name (上游相对路径) 对应的 body (文件字节)，返回已验证的字节。"""
    if hashlib.sha256(body).hexdigest() != FILES[name]:
        raise ValueError(f"资源摘要不符：{name}")
    return body


def fetch(directory: Path) -> None:
    """向 directory (Path) 下载约 11 MB 的碰撞、惯性与许可文件，无返回值。"""

    def retrieve(name: str) -> None:
        """按 name (清单路径字符串) 验证已有文件或下载缺失项，无返回值。"""
        dest = directory / name
        if dest.is_file():
            _verify(name, dest.read_bytes())
            return
        with urllib.request.urlopen(BASE_URL + name, timeout=30) as response:
            body = _verify(name, response.read(4 * 1024 * 1024))
        dest.parent.mkdir(parents=True, exist_ok=True)
        with NamedTemporaryFile(dir=dest.parent, delete=False) as temp:
            temp.write(body)
        Path(temp.name).replace(dest)

    with ThreadPoolExecutor(max_workers=6) as pool:
        list(pool.map(retrieve, FILES))


def load_model(name: str, directory: Path) -> mj.MjModel:
    """从 directory (Path) 读取 name (cf2、go1 或 g1) 并返回 MuJoCo 模型。

    只去掉外观网格，保留接触几何、质量、关节和控制器。加入水平地面。
    """
    if name not in SOURCES:
        raise ValueError(f"模型名必须是 {tuple(SOURCES)} 之一")
    path = SOURCES[name]
    prefix = path.split("/")[0] + "/"
    assets = {
        key.removeprefix(prefix): _verify(key, (directory / key).read_bytes())
        for key in FILES
        if key.startswith(prefix)
    }
    root = ET.fromstring(assets.pop(f"{name}.xml"))
    assets.pop("LICENSE")
    for body in root.iter("body"):
        for visual in body.findall("geom[@class='visual']"):
            body.remove(visual)
    asset = root.find("asset")
    world = root.find("worldbody")
    if asset is None or world is None:
        raise ValueError("缺少模型描述")
    for mesh in asset.findall("mesh"):
        if "assets/" + mesh.attrib["file"] not in assets:
            asset.remove(mesh)
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05")
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets)
