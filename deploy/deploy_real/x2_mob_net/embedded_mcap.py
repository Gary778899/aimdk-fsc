"""在工作站使用 MCAP 内嵌 ROS 2 消息定义读回 CDR。"""

import struct


def iter_messages(source, topics=None):
    """按 MCAP 文件顺序产生话题、类型、记录时间、解码消息和错误；topics 限定解码范围。"""
    from mcap.exceptions import McapError
    from mcap.reader import make_reader
    from rosbags.serde import SerdeError
    from rosbags.typesys import Stores, TypesysError, get_typestore, get_types_from_msg

    files = [source]
    if source.is_dir():
        import yaml

        metadata = yaml.safe_load((source / "metadata.yaml").read_text(encoding="utf-8"))
        files = [source / name for name in metadata["rosbag2_bagfile_information"]["relative_file_paths"]]

    store = get_typestore(Stores.EMPTY)
    registered = set()
    try:
        for path in files:
            with path.open("rb") as file:
                for schema, channel, record in make_reader(file).iter_messages(log_time_order=False):
                    kind = schema.name if schema is not None else ""
                    message, error = None, None
                    if topics is None or channel.topic in topics:
                        try:
                            if schema is None or schema.encoding != "ros2msg" or channel.message_encoding != "cdr":
                                raise ValueError("需要内嵌 ros2msg 定义及 CDR 消息")
                            key = (schema.name, schema.data)
                            if key not in registered:
                                store.register(get_types_from_msg(schema.data.decode("utf-8"), kind))
                                registered.add(key)
                            message = store.deserialize_cdr(record.data, kind)
                        except (TypesysError, SerdeError, ValueError, AssertionError, KeyError, struct.error) as exc:
                            error = str(exc) or type(exc).__name__
                    yield channel.topic, kind, record.log_time, message, error
    except McapError as exc:
        raise ValueError(f"MCAP 读回失败：{exc}") from exc
