"""mowbite-host: installs signed bundles of MowBite OS and tells how the OS is, without ROS."""


class Refused(Exception):
    """A step does not go on; reason is a name of the catalog, the text says why, fields are those the catalog names
    for the reason. Nothing has been switched."""

    def __init__(self, reason, text, **fields):
        super().__init__(text)
        self.reason = reason
        self.fields = fields


class Aborted(Exception):
    """update.abort ended the update before its switch."""
