class SetMode:
    class Request:
        def __init__(s, custom_mode=''): s.custom_mode = custom_mode
class CommandBool:
    class Request:
        def __init__(s, value=False): s.value = value
class CommandTOL:
    class Request:
        def __init__(s, altitude=0.0): s.altitude = altitude
class StreamRate:
    class Request: pass
