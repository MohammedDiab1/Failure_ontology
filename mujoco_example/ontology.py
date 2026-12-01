"""Read-only queries on failure_ontology/owl/failure_geom.owl.

Only rdflib is used: the file is parsed as RDF and the class axioms are read
directly. No OWL reasoner is run and the owl:imports (DUL, ROS) are not
fetched, so imported classes appear by name only.
"""
from pathlib import Path

import rdflib
from rdflib import OWL, RDF, RDFS
from rdflib.collection import Collection

OWL_FILE = (Path(__file__).resolve().parent.parent
            / "failure_ontology" / "owl" / "failure_geom.owl")

GEOM = rdflib.Namespace("http://www.ease-crc.org/ont/geom.owl#")
DUL = rdflib.Namespace("http://www.ontologydesignpatterns.org/ont/dul/DUL.owl#")
PREFIXES = {str(GEOM): "", str(DUL): "DUL:",
            "http://www.ease-crc.org/ont/ROS.owl#": "ROS:"}


class FailureOntology:
    def __init__(self, path=OWL_FILE):
        self.path = Path(path)
        self.g = rdflib.Graph()
        self.g.parse(str(self.path), format="xml")

    # -- names ---------------------------------------------------------------
    def uri(self, name):
        return GEOM[name]

    def name(self, uri):
        s = str(uri)
        for ns, prefix in PREFIXES.items():
            if s.startswith(ns):
                return prefix + s[len(ns):]
        return s

    def has_class(self, name):
        return (self.uri(name), RDF.type, OWL.Class) in self.g

    def has_individual(self, name):
        return (self.uri(name), RDF.type, OWL.NamedIndividual) in self.g

    def comment(self, name):
        texts = [str(o) for o in self.g.objects(self.uri(name), RDFS.comment)]
        return texts[0].split("\n")[0].strip() if texts else None

    # -- class hierarchy -----------------------------------------------------
    def _named_parents(self, uri):
        return sorted(o for o in self.g.objects(uri, RDFS.subClassOf)
                      if isinstance(o, rdflib.URIRef))

    def _ancestors(self, uri):
        """Named superclasses, nearest first (breadth first)."""
        seen, frontier = [], [uri]
        while frontier:
            nxt = []
            for c in frontier:
                for p in self._named_parents(c):
                    if p not in seen:
                        seen.append(p)
                        nxt.append(p)
            frontier = nxt
        return seen

    def superclasses(self, name):
        return [self.name(c) for c in self._ancestors(self.uri(name))]

    def equivalents(self, name):
        u = self.uri(name)
        eq = set(self.g.objects(u, OWL.equivalentClass))
        eq |= set(self.g.subjects(OWL.equivalentClass, u))
        return sorted(self.name(e) for e in eq if isinstance(e, rdflib.URIRef))

    def subclasses(self, name):
        return sorted(self.name(s) for s in
                      self.g.subjects(RDFS.subClassOf, self.uri(name))
                      if isinstance(s, rdflib.URIRef))

    def is_subclass_of(self, name, ancestor):
        return name == ancestor or ancestor in self.superclasses(name)

    # -- restrictions --------------------------------------------------------
    def _restrictions(self, uri, inherited=True):
        """Yield (declaring class, restriction node) for subClassOf axioms."""
        for c in [uri] + (self._ancestors(uri) if inherited else []):
            for o in self.g.objects(c, RDFS.subClassOf):
                if (o, RDF.type, OWL.Restriction) in self.g:
                    yield c, o

    def _fillers(self, name, prop, inherited=True):
        """[(quantifier, filler, declaring class)] for restrictions on prop."""
        out = []
        for c, r in self._restrictions(self.uri(name), inherited):
            if self.g.value(r, OWL.onProperty) != prop:
                continue
            for quant, label in ((OWL.allValuesFrom, "only"),
                                 (OWL.someValuesFrom, "some")):
                v = self.g.value(r, quant)
                if isinstance(v, rdflib.URIRef):
                    out.append((label, self.name(v), self.name(c)))
        return out

    def causes(self, diagnosis):
        """describesAsCause fillers of a diagnosis class (own and inherited)."""
        return self._fillers(diagnosis, GEOM.describesAsCause)

    def treatments(self, diagnosis):
        """describesAsTreatment fillers of a diagnosis class."""
        return self._fillers(diagnosis, GEOM.describesAsTreatment)

    def answering_component(self, querying):
        """Component class a Querying subclass is answered by (isAnsweredBy only)."""
        for quant, filler, _ in self._fillers(querying, GEOM.isAnsweredBy,
                                              inherited=False):
            if quant == "only":
                return filler
        return None

    def diagnoses_caused_by(self, component):
        """Diagnosis classes whose own describesAsCause filler is component."""
        out = []
        for d in self.g.subjects(RDF.type, OWL.Class):
            if not isinstance(d, rdflib.URIRef):
                continue
            n = self.name(d)
            if any(q == "only" and f == component for q, f, _ in
                   self._fillers(n, GEOM.describesAsCause, inherited=False)):
                out.append(n)
        return sorted(out)

    def _classified_union(self, node, under_classifies=False):
        """Collect the classes named under a 'DUL:classifies some (...)' filler
        anywhere inside a nested class expression."""
        g, found = self.g, []
        if isinstance(node, rdflib.URIRef):
            return [self.name(node)] if under_classifies else []
        for coll in (OWL.unionOf, OWL.intersectionOf):
            lst = g.value(node, coll)
            if lst is not None:
                for item in Collection(g, lst):
                    found += self._classified_union(item, under_classifies)
        filler = g.value(node, OWL.someValuesFrom)
        if filler is not None:
            is_classifies = g.value(node, OWL.onProperty) == DUL.classifies
            found += self._classified_union(filler, is_classifies)
        return found

    def explaining_diagnoses(self, symptom):
        """Diagnosis classes that the ontology lists as explanations of a
        symptom class.  They come from axioms of the form
            Symptom subClassOf (inverse narrativeRole) some
                (FailureNarrative and narrativeRole some
                    (FailureExplanation and DUL:classifies some (D1 or D2 ..)))
        """
        out = []
        for _, r in self._restrictions(self.uri(symptom)):
            prop = self.g.value(r, OWL.onProperty)
            if self.g.value(prop, OWL.inverseOf) != GEOM.narrativeRole:
                continue
            for d in self._classified_union(r):
                if d not in out:
                    out.append(d)
        return sorted(out)
