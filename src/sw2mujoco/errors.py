class ModelError(Exception):
    """Something in the drawing, the MATLAB files or the project file has to be fixed first."""


class NeedsMatlab(ModelError):
    """The built-in reader has come to a line that only MATLAB can run."""

    def __init__(self, file, line):
        super().__init__(f'{file}: "{line}" needs MATLAB to run; the built-in reader only '
                         'understands plain assignments')
        self.line = line
