"""Resolve output destinations before capture, without post-record media moves."""
from pathlib import Path
from tempfile import TemporaryDirectory


def configured_path(parent: Path, value: str) -> Path:
    """Resolve relative destination overrides against the requested episode's parent."""
    return (Path(parent) / value).resolve()


class OutputLayout:
    def __init__(self,output,config):
        self.output=Path(output).resolve()
        def selected(value,default):
            if value is None:return default
            return configured_path(self.output.parent, value)
        both=config.format=='both'
        if both and (config.raw_path is None or config.reference_path is None) and self.output.exists():
            raise FileExistsError(f'output directory already exists: {self.output}')
        self.raw=(selected(config.raw_path,self.output/'raw' if both else self.output)
                  if config.format in ('raw','both') else None)
        self.reference=(selected(config.reference_path,self.output/'reference' if both else self.output)
                        if config.enabled else None)
        self.diagnostics=selected(config.diagnostics_path,None) if config.diagnostics_path else None
        roots=[path for path in (self.raw,self.reference,self.diagnostics) if path is not None]
        for i,path in enumerate(roots):
            for other in roots[i+1:]:
                if path==other or path in other.parents or other in path.parents:
                    raise ValueError('raw, reference and diagnostics output paths must not overlap')
        for path in roots:
            if path.exists():raise FileExistsError(f'output directory already exists: {path}')
        self._temporary=None
        self.roots=roots

    def reserve(self):
        for path in self.roots:path.mkdir(parents=True,exist_ok=False)
        if self.raw is not None:self.native=self.raw
        elif self.diagnostics is not None:self.native=self.diagnostics
        else:
            spool_parent=(self.reference or self.output).parent
            spool_parent.mkdir(parents=True,exist_ok=True)
            self._temporary=TemporaryDirectory(prefix='.collector-metadata-',dir=spool_parent)
            self.native=Path(self._temporary.name)/'session'
            self.native.mkdir()
        return self

    def report(self):
        return {'format':'both' if self.raw and self.reference else 'raw' if self.raw else 'reference',
                'raw_path':str(self.raw) if self.raw else None,
                'reference_path':str(self.reference) if self.reference else None,
                'diagnostics_path':str(self.diagnostics) if self.diagnostics else None,
                'payloads_retained':self.raw is not None,
                'metadata_spool':'temporary headers only' if self._temporary else None}

    def close(self):
        if self._temporary is not None:self._temporary.cleanup();self._temporary=None
